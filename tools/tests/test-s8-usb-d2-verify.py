#!/usr/bin/env python3
"""Host unit & end-to-end mock-usbmuxd/lockdownd/AFC tests for tools/s8-usb-d2-verify.py.

Verifies:
  1. Ephemeral RSA-2048 X.509 v3 Root/Host/Device cert generation with stock /usr/bin/openssl
     (LibreSSL) from a real PKCS#1 RSA PUBLIC KEY, validated via `openssl verify -CAfile`.
  2. Full CLI end-to-end run against a mock usbmuxd + lockdownd (real mutual TLS 1.2/1.3)
     + mock AFC (`CFA6LPAA`) server: ListDevices -> QueryType -> GetValue -> Pair (2x
     PairingDialogResponsePending -> success) -> StartSession (TLS) -> StartService(com.apple.afc)
     -> GetDeviceInfo -> ReadDir -> 4096 B ZLP & 65537 B bulk SHA-256 round-trips -> Unpair.
  3. Negative paths: UserDeniedPairing fails fast; AFC readback corruption fails with SHA-256 error;
     zero sensitive private keys or serial numbers emitted to stdout or --json-out.
"""
from __future__ import annotations

import importlib.util
import json
import os
from pathlib import Path
import plistlib
import socket
import ssl
import struct
import subprocess
import sys
import tempfile
import threading
import unittest

TOOLS_DIR = Path(__file__).resolve().parents[1]
SCRIPT_PATH = TOOLS_DIR / "s8-usb-d2-verify.py"

SPEC = importlib.util.spec_from_file_location("s8_usb_d2_verify", SCRIPT_PATH)
assert SPEC is not None and SPEC.loader is not None
MOD = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MOD)


def _recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        c = sock.recv(n - len(buf))
        if not c:
            raise EOFError("short read")
        buf.extend(c)
    return bytes(buf)


class MockDeviceServer:
    """In-process mock usbmuxd + lockdownd (real mutual TLS) + AFC + DiagnosticsRelay server."""

    def __init__(
        self,
        tmpdir: Path,
        deny_pair: bool = False,
        corrupt_afc: bool = False,
        activation_state: str = "Activated",
    ):
        self.tmpdir = tmpdir
        self.deny_pair = deny_pair
        self.corrupt_afc = corrupt_afc
        self.activation_state = activation_state
        self.sock_path = str(tmpdir / "m.sock")
        self.afc_port = 51234
        self.diag_port = 51235
        self.pair_attempts = 0
        self.unpaired = False
        self.stopped_session = False
        self.afc_files: dict[str, bytes] = {}
        self.afc_removed: list[str] = []
        self.diag_rx_wire_sizes: list[int] = []
        self.diag_goodbye = False
        self._handles: dict[int, tuple[str, int, int]] = {}
        self._next_handle = 1
        self._stop = threading.Event()

        # Generate ephemeral mock device RSA-2048 key and PKCS#1 public key (exact lockdownd format).
        self.dev_key_path = tmpdir / "mock_dev.key"
        key_pem = subprocess.check_output(["/usr/bin/openssl", "genrsa", "2048"], stderr=subprocess.DEVNULL)
        self.dev_key_path.write_bytes(key_pem)
        os.chmod(self.dev_key_path, 0o600)
        self.dev_pub_pkcs1 = subprocess.check_output(
            ["/usr/bin/openssl", "rsa", "-in", str(self.dev_key_path), "-RSAPublicKey_out"],
            stderr=subprocess.DEVNULL,
        )
        assert b"BEGIN RSA PUBLIC KEY" in self.dev_pub_pkcs1

        self._saved_root_cert: bytes = b""
        self._saved_dev_cert: bytes = b""
        self._srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            self._srv.bind(self.sock_path)
            self._srv.listen(8)
        except Exception:
            self._srv.close()
            raise
        self._srv.settimeout(0.2)
        self._threads: list[threading.Thread] = []
        self._accept_thread = threading.Thread(target=self._accept_loop, daemon=True)
        self._accept_thread.start()

    def close(self) -> None:
        self._stop.set()
        try:
            self._srv.close()
        except Exception:
            pass
        self._accept_thread.join(timeout=2.0)
        for t in self._threads:
            t.join(timeout=2.0)

    def _accept_loop(self) -> None:
        while not self._stop.is_set():
            try:
                conn, _ = self._srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            t = threading.Thread(target=self._handle_mux, args=(conn,), daemon=True)
            t.start()
            self._threads.append(t)

    def _mux_send(self, conn: socket.socket, tag: int, obj: dict) -> None:
        body = plistlib.dumps(obj, fmt=plistlib.FMT_XML)
        conn.sendall(struct.pack("<IIII", 16 + len(body), 1, 8, tag) + body)

    def _handle_mux(self, conn: socket.socket) -> None:
        try:
            conn.settimeout(5.0)
            rhdr = _recv_exact(conn, 16)
            rlen, _ver, _msg, tag = struct.unpack("<IIII", rhdr)
            req = plistlib.loads(_recv_exact(conn, rlen - 16))
            mtype = req.get("MessageType")
            if mtype == "ListDevices":
                self._mux_send(conn, tag, {
                    "DeviceList": [{
                        "DeviceID": 9,
                        "MessageType": "Attached",
                        "Properties": {
                            "ConnectionSpeed": 480000000,
                            "ConnectionType": "USB",
                            "DeviceID": 9,
                            "ProductID": 0x12A8,
                            "SerialNumber": "SECRET_TEST_SERIAL_DO_NOT_LEAK",
                        },
                    }],
                })
                return
            if mtype == "Connect":
                port = socket.ntohs(int(req["PortNumber"]))
                self._mux_send(conn, tag, {"MessageType": "Result", "Number": 0})
                if port == MOD.LOCKDOWN_PORT:
                    self._handle_lockdown(conn)
                elif port == self.afc_port:
                    self._handle_afc(conn)
                elif port == self.diag_port:
                    self._handle_diag(conn)
        except Exception:
            pass
        finally:
            try:
                conn.close()
            except Exception:
                pass

    def _ld_recv(self, conn: socket.socket) -> dict:
        n = struct.unpack(">I", _recv_exact(conn, 4))[0]
        return plistlib.loads(_recv_exact(conn, n))

    def _ld_send(self, conn: socket.socket, obj: dict) -> None:
        raw = plistlib.dumps(obj, fmt=plistlib.FMT_XML)
        conn.sendall(struct.pack(">I", len(raw)) + raw)

    def _handle_lockdown(self, conn: socket.socket) -> None:
        tls_conn: socket.socket = conn
        try:
            while not self._stop.is_set():
                try:
                    req = self._ld_recv(tls_conn)
                except EOFError:
                    return
                r = req.get("Request")
                if r == "QueryType":
                    self._ld_send(tls_conn, {"Request": "QueryType", "Type": "com.apple.mobile.lockdown"})
                elif r == "GetValue":
                    k = req.get("Key")
                    vals = {
                        "DeviceClass": "iPhone",
                        "ProductType": "iPhone18,3",
                        "ProductVersion": "26.6.2",
                        "BuildVersion": "23G90",
                        "ActivationState": self.activation_state,
                        "DevicePublicKey": self.dev_pub_pkcs1,
                    }
                    self._ld_send(tls_conn, {"Request": "GetValue", "Key": k, "Value": vals[k]})
                elif r == "Pair":
                    self.pair_attempts += 1
                    if self.deny_pair:
                        self._ld_send(tls_conn, {"Request": "Pair", "Error": "UserDeniedPairing"})
                        continue
                    if self.pair_attempts < 3:
                        self._ld_send(tls_conn, {"Request": "Pair", "Error": "PairingDialogResponsePending"})
                        continue
                    pr = req["PairRecord"]
                    self._saved_root_cert = bytes(pr["RootCertificate"])
                    self._saved_dev_cert = bytes(pr["DeviceCertificate"])
                    self._ld_send(tls_conn, {"Request": "Pair", "EscrowBag": b"MOCK_ESCROW_BAG_32_BYTES_0123456"})
                elif r == "StartSession":
                    dev_crt = self.tmpdir / "srv_dev.crt"
                    root_crt = self.tmpdir / "srv_root.crt"
                    dev_crt.write_bytes(self._saved_dev_cert)
                    root_crt.write_bytes(self._saved_root_cert)
                    self._ld_send(tls_conn, {
                        "Request": "StartSession",
                        "EnableSessionSSL": True,
                        "SessionID": "MOCK-SESSION-1",
                    })
                    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
                    ctx.verify_mode = ssl.CERT_REQUIRED
                    ctx.load_verify_locations(cafile=str(root_crt))
                    ctx.load_cert_chain(certfile=str(dev_crt), keyfile=str(self.dev_key_path))
                    tls_conn = ctx.wrap_socket(tls_conn, server_side=True)
                elif r == "StartService":
                    svc = req["Service"]
                    if svc == "com.apple.afc":
                        self._ld_send(tls_conn, {
                            "Request": "StartService",
                            "Service": svc,
                            "Port": self.afc_port,
                            "EnableServiceSSL": False,
                        })
                    elif svc == "com.apple.mobile.diagnostics_relay":
                        self._ld_send(tls_conn, {
                            "Request": "StartService",
                            "Service": svc,
                            "Port": self.diag_port,
                            "EnableServiceSSL": True,
                        })
                    else:
                        self._ld_send(tls_conn, {"Request": "StartService", "Error": "InvalidService"})
                elif r == "StopSession":
                    self.stopped_session = True
                    self._ld_send(tls_conn, {"Request": "StopSession"})
                    return
                elif r == "Unpair":
                    self.unpaired = True
                    self._ld_send(tls_conn, {"Request": "Unpair"})
        finally:
            if tls_conn is not conn:
                try:
                    tls_conn.close()
                except Exception:
                    pass

    def _afc_send(self, conn: socket.socket, pnum: int, op: int, payload: bytes) -> None:
        total = MOD.AFC_HDR_STRUCT.size + len(payload)
        hdr = MOD.AFC_HDR_STRUCT.pack(MOD.AFC_MAGIC, total, total, pnum, op)
        conn.sendall(hdr + payload)

    def _handle_afc(self, conn: socket.socket) -> None:
        while not self._stop.is_set():
            try:
                raw_hdr = _recv_exact(conn, MOD.AFC_HDR_STRUCT.size)
            except EOFError:
                return
            magic, entire_len, this_len, pnum, op = MOD.AFC_HDR_STRUCT.unpack(raw_hdr)
            assert magic == MOD.AFC_MAGIC
            hdr_body = _recv_exact(conn, this_len - MOD.AFC_HDR_STRUCT.size)
            data_body = _recv_exact(conn, entire_len - this_len)
            if op == MOD.AFC_OP_GET_DEV_INFO:
                self._afc_send(conn, pnum, MOD.AFC_OP_DATA, b"Model\x00iPhone18,3\x00FSFreeBytes\x001000000\x00")
            elif op == MOD.AFC_OP_READ_DIR:
                self._afc_send(conn, pnum, MOD.AFC_OP_DATA, b".\x00..\x00DCIM\x00Downloads\x00")
            elif op == MOD.AFC_OP_GET_FILE_INFO:
                self._afc_send(conn, pnum, MOD.AFC_OP_DATA, b"st_ifmt\x00S_IFDIR\x00st_nlink\x002\x00")
            elif op == MOD.AFC_OP_FILE_OPEN:
                mode = struct.unpack_from("<Q", hdr_body, 0)[0]
                path = hdr_body[8:].rstrip(b"\x00").decode("utf-8")
                h = self._next_handle
                self._next_handle += 1
                if mode == MOD.AFC_FOPEN_WRONLY:
                    self.afc_files[path] = b""
                self._handles[h] = (path, mode, 0)
                self._afc_send(conn, pnum, MOD.AFC_OP_FILE_OPEN_RES, struct.pack("<Q", h))
            elif op == MOD.AFC_OP_FILE_WRITE:
                if self.activation_state not in ("Activated", "FactoryActivated"):
                    # Exact stock 23G90 libafc.dylib behavior: return status 1 and drop connection.
                    self._afc_send(conn, pnum, MOD.AFC_OP_STATUS, struct.pack("<Q", 1))
                    return
                h = struct.unpack_from("<Q", hdr_body, 0)[0]
                path, mode, off = self._handles[h]
                self.afc_files[path] += data_body
                self._handles[h] = (path, mode, off + len(data_body))
                self._afc_send(conn, pnum, MOD.AFC_OP_STATUS, struct.pack("<Q", 0))
            elif op == MOD.AFC_OP_FILE_READ:
                h, sz = struct.unpack_from("<QQ", hdr_body, 0)
                path, mode, off = self._handles[h]
                chunk = bytearray(self.afc_files[path][off:off + sz])
                if self.corrupt_afc and chunk:
                    chunk[0] ^= 0xFF
                self._handles[h] = (path, mode, off + len(chunk))
                self._afc_send(conn, pnum, MOD.AFC_OP_DATA, bytes(chunk))
            elif op == MOD.AFC_OP_FILE_CLOSE:
                h = struct.unpack_from("<Q", hdr_body, 0)[0]
                self._handles.pop(h, None)
                self._afc_send(conn, pnum, MOD.AFC_OP_STATUS, struct.pack("<Q", 0))
            elif op == MOD.AFC_OP_REMOVE_PATH:
                path = hdr_body.rstrip(b"\x00").decode("utf-8")
                self.afc_files.pop(path, None)
                self.afc_removed.append(path)
                self._afc_send(conn, pnum, MOD.AFC_OP_STATUS, struct.pack("<Q", 0))

    def _handle_diag(self, conn: socket.socket) -> None:
        dev_crt = self.tmpdir / "srv_dev.crt"
        root_crt = self.tmpdir / "srv_root.crt"
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ctx.verify_mode = ssl.CERT_REQUIRED
        ctx.load_verify_locations(cafile=str(root_crt))
        ctx.load_cert_chain(certfile=str(dev_crt), keyfile=str(self.dev_key_path))
        tls_conn = ctx.wrap_socket(conn, server_side=True)
        try:
            while not self._stop.is_set():
                try:
                    n = struct.unpack(">I", _recv_exact(tls_conn, 4))[0]
                    raw = _recv_exact(tls_conn, n)
                except EOFError:
                    return
                self.diag_rx_wire_sizes.append(4 + n)
                req = plistlib.loads(raw)
                r = req.get("Request")
                if r == "IORegistry":
                    if req.get("EntryClass") == "IOPlatformExpert":
                        self._ld_send(tls_conn, {
                            "Status": "Success",
                            "Diagnostics": {"IORegistry": {"IOClass": "GenericARMPE", "IOPlatformExpert": True}},
                        })
                    elif req.get("CurrentPlane") == "IOService":
                        children = [{"IORegistryEntryName": f"Node{i}", "IOClass": "IOService"} for i in range(120)]
                        self._ld_send(tls_conn, {
                            "Status": "Success",
                            "Diagnostics": {"IORegistry": {"IORegistryEntryName": "Root", "IORegistryEntryChildren": children}},
                        })
                    else:
                        self._ld_send(tls_conn, {"Status": "InvalidRequest"})
                elif r == "Goodbye":
                    self.diag_goodbye = True
                    self._ld_send(tls_conn, {"Status": "Success"})
                    return
                else:
                    self._ld_send(tls_conn, {"Status": "UnknownRequest"})
        finally:
            try:
                tls_conn.close()
            except Exception:
                pass


class TestS8UsbD2Verify(unittest.TestCase):
    def test_libressl_x509_chain_verification(self) -> None:
        with tempfile.TemporaryDirectory(prefix="s8-d2-certtest-") as td:
            p = Path(td)
            dev_key = p / "dev.key"
            dev_key.write_bytes(subprocess.check_output(["/usr/bin/openssl", "genrsa", "2048"], stderr=subprocess.DEVNULL))
            dev_pub = subprocess.check_output(
                ["/usr/bin/openssl", "rsa", "-in", str(dev_key), "-RSAPublicKey_out"],
                stderr=subprocess.DEVNULL,
            )
            bundle = MOD.generate_pairing_bundle(p, dev_pub, openssl_bin="/usr/bin/openssl", valid_days=365)
            out = subprocess.check_output(
                ["/usr/bin/openssl", "verify", "-CAfile", str(bundle["root_cert_path"]),
                 str(bundle["host_cert_path"]), str(bundle["dev_cert_path"])],
                text=True,
                stderr=subprocess.STDOUT,
            )
            self.assertEqual(out.count(": OK"), 2, out)

    def test_full_d2_end_to_end_tls_and_afc_roundtrip(self) -> None:
        with tempfile.TemporaryDirectory(dir="/tmp", prefix="s8d2-") as td:
            p = Path(td)
            srv = MockDeviceServer(p)
            json_out = p / "summary.json"
            try:
                proc = subprocess.run(
                    [sys.executable, str(SCRIPT_PATH),
                     "--usbmuxd-sock", srv.sock_path,
                     "--wait-device", "5",
                     "--pair-timeout", "10",
                     "--pair-poll", "0.05",
                     "--json-out", str(json_out)],
                    text=True,
                    capture_output=True,
                    check=False,
                )
            finally:
                srv.close()

            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            self.assertIn("TRUST_DIALOG_PENDING", proc.stdout)
            self.assertIn("PASS: D2-Full", proc.stdout)
            self.assertNotIn("SECRET_TEST_SERIAL_DO_NOT_LEAK", proc.stdout)
            self.assertNotIn("BEGIN RSA PRIVATE KEY", proc.stdout)
            self.assertEqual(srv.pair_attempts, 3)
            self.assertTrue(srv.stopped_session)
            self.assertTrue(srv.unpaired)
            self.assertEqual(set(srv.afc_removed), {"/s8-d2-zlp-4096.tmp", "/s8-d2-bulk-65537.tmp"})
            self.assertEqual(srv.afc_files, {})

            summary = json.loads(json_out.read_text())
            self.assertEqual(summary["product_id"], 0x12A8)
            self.assertEqual(summary["connection_speed"], 480000000)
            self.assertEqual(summary["query_type"], "com.apple.mobile.lockdown")
            self.assertEqual(summary["product_type"], "iPhone18,3")
            self.assertEqual(summary["build_version"], "23G90")
            self.assertEqual(summary["activation_state"], "Activated")
            self.assertTrue(summary["paired"])
            self.assertEqual(summary["escrow_bag_bytes"], 32)
            self.assertIn("TLS", summary["tls_version"])
            self.assertEqual(summary["afc_root_ifmt"], "S_IFDIR")
            self.assertEqual(summary["afc_rw_mode"], "rw_roundtrip")
            self.assertEqual(len(summary["afc_zlp_4096_sha256"]), 64)
            self.assertEqual(len(summary["afc_bulk_65537_sha256"]), 64)
            self.assertEqual(summary["diag_zlp_tx_bytes"], MOD.ZLP_TEST_SIZE)
            self.assertEqual(summary["diag_bulk_tx_bytes"], MOD.BULK_TEST_SIZE)
            self.assertGreaterEqual(summary["diag_ioreg_rx_bytes"], MOD.ZLP_TEST_SIZE)
            self.assertEqual(len(summary["diag_ioreg_rx_sha256"]), 64)
            self.assertEqual(srv.diag_rx_wire_sizes[:2], [MOD.ZLP_TEST_SIZE, MOD.BULK_TEST_SIZE])
            self.assertTrue(srv.diag_goodbye)
            self.assertNotIn("SECRET_TEST_SERIAL_DO_NOT_LEAK", json_out.read_text())

    def test_unactivated_device_uses_diagnostics_relay_without_afc_orphan(self) -> None:
        with tempfile.TemporaryDirectory(dir="/tmp", prefix="s8d2-") as td:
            p = Path(td)
            srv = MockDeviceServer(p, activation_state="Unactivated")
            json_out = p / "summary_unact.json"
            try:
                proc = subprocess.run(
                    [sys.executable, str(SCRIPT_PATH),
                     "--usbmuxd-sock", srv.sock_path,
                     "--wait-device", "5",
                     "--pair-timeout", "10",
                     "--pair-poll", "0.05",
                     "--json-out", str(json_out)],
                    text=True,
                    capture_output=True,
                    check=False,
                )
            finally:
                srv.close()

            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            self.assertIn("ActivationState=Unactivated", proc.stdout)
            self.assertIn("AFC FileWrite skipped", proc.stdout)
            self.assertIn("DiagnosticsRelay ZLP/Bulk PASS", proc.stdout)
            self.assertEqual(srv.afc_files, {})
            self.assertTrue(srv.diag_goodbye)
            self.assertTrue(srv.unpaired)
            summary = json.loads(json_out.read_text())
            self.assertEqual(summary["activation_state"], "Unactivated")
            self.assertEqual(summary["afc_rw_mode"], "ro_unactivated")
            self.assertEqual(summary["afc_root_ifmt"], "S_IFDIR")
            self.assertEqual(summary["afc_zlp_4096_sha256"], "")
            self.assertEqual(summary["diag_zlp_tx_bytes"], MOD.ZLP_TEST_SIZE)
            self.assertEqual(summary["diag_bulk_tx_bytes"], MOD.BULK_TEST_SIZE)
            self.assertGreaterEqual(summary["diag_ioreg_rx_bytes"], MOD.ZLP_TEST_SIZE)
            self.assertEqual(srv.diag_rx_wire_sizes[:2], [MOD.ZLP_TEST_SIZE, MOD.BULK_TEST_SIZE])

    def test_afc_file_write_error_not_masked_by_close_eof(self) -> None:
        c_sock, s_sock = socket.socketpair()

        def server() -> None:
            try:
                # 1. FileOpen -> handle 1
                raw_hdr = _recv_exact(s_sock, MOD.AFC_HDR_STRUCT.size)
                _, entire, this_len, pnum, op = MOD.AFC_HDR_STRUCT.unpack(raw_hdr)
                assert op == MOD.AFC_OP_FILE_OPEN
                _recv_exact(s_sock, entire - MOD.AFC_HDR_STRUCT.size)
                resp = struct.pack("<Q", 1)
                tot = MOD.AFC_HDR_STRUCT.size + len(resp)
                s_sock.sendall(MOD.AFC_HDR_STRUCT.pack(MOD.AFC_MAGIC, tot, tot, pnum, MOD.AFC_OP_FILE_OPEN_RES) + resp)
                # 2. FileWrite -> return status 1 without draining payload, then close socket.
                raw_hdr = _recv_exact(s_sock, MOD.AFC_HDR_STRUCT.size)
                _, _, this_len, pnum, op = MOD.AFC_HDR_STRUCT.unpack(raw_hdr)
                assert op == MOD.AFC_OP_FILE_WRITE
                _recv_exact(s_sock, this_len - MOD.AFC_HDR_STRUCT.size)
                resp = struct.pack("<Q", 1)
                tot = MOD.AFC_HDR_STRUCT.size + len(resp)
                s_sock.sendall(MOD.AFC_HDR_STRUCT.pack(MOD.AFC_MAGIC, tot, tot, pnum, MOD.AFC_OP_STATUS) + resp)
            finally:
                s_sock.close()

        t = threading.Thread(target=server, daemon=True)
        t.start()
        try:
            afc = MOD.AfcClient(c_sock)
            with self.assertRaises(RuntimeError) as ctx:
                afc.roundtrip_verify("/s8-d2-zlp-4096.tmp", b"A" * 4096)
            self.assertIn("AFC FileWrite failed with status 1", str(ctx.exception))
        finally:
            c_sock.close()
            t.join(timeout=2.0)

    def test_user_denied_pairing_fails_fast(self) -> None:
        with tempfile.TemporaryDirectory(dir="/tmp", prefix="s8d2-") as td:
            srv = MockDeviceServer(Path(td), deny_pair=True)
            try:
                proc = subprocess.run(
                    [sys.executable, str(SCRIPT_PATH),
                     "--usbmuxd-sock", srv.sock_path,
                     "--wait-device", "5",
                     "--pair-timeout", "10",
                     "--pair-poll", "0.05"],
                    text=True,
                    capture_output=True,
                    check=False,
                )
            finally:
                srv.close()
            self.assertNotEqual(proc.returncode, 0)
            self.assertIn("UserDeniedPairing", proc.stderr)
            self.assertEqual(srv.pair_attempts, 1)

    def test_afc_corruption_detected(self) -> None:
        with tempfile.TemporaryDirectory(dir="/tmp", prefix="s8d2-") as td:
            srv = MockDeviceServer(Path(td), corrupt_afc=True)
            try:
                proc = subprocess.run(
                    [sys.executable, str(SCRIPT_PATH),
                     "--usbmuxd-sock", srv.sock_path,
                     "--wait-device", "5",
                     "--pair-timeout", "10",
                     "--pair-poll", "0.05"],
                    text=True,
                    capture_output=True,
                    check=False,
                )
            finally:
                srv.close()
            self.assertNotEqual(proc.returncode, 0)
            self.assertIn("SHA-256 mismatch", proc.stderr)
            self.assertIn("/s8-d2-zlp-4096.tmp", srv.afc_removed)


if __name__ == "__main__":
    unittest.main()
