#!/usr/bin/env python3
"""Host-side S8 Stage D2-Full verification helper over /var/run/usbmuxd.

Pure Python standard library + stock macOS LibreSSL (/usr/bin/openssl genrsa / dgst).
Zero external Python packages, zero LibreSSL -extfile/-force_pubkey fragility, and
zero hardcoded device identities, certificates, or private keys.

End-to-end sequence:
  1. usbmuxd ListDevices -> find USB iOS device (default PID 0x12a8)
  2. usbmuxd Connect(62078) -> lockdownd QueryType + GetValue(DevicePublicKey & metadata)
  3. Generate ephemeral RSA-2048 X.509 v3 Root/Host/Device certificates (DER + openssl dgst)
  4. lockdownd Pair (prints TRUST_DIALOG_PENDING & retries until tapped or timeout)
  5. lockdownd StartSession -> mutual-TLS upgrade on the existing socket
  6. lockdownd StartService("com.apple.afc") -> GetDeviceInfo, ReadDirectory("/"),
     GetFileInfo("/"), and (when Activated/FactoryActivated) 4096 B ZLP & 65537 B bulk
     SHA-256 round-trips; on Unactivated devices stock 23G90 libafc.dylib blocks FileWrite
     with status 1, so no orphan file is created
  7. lockdownd StartService("com.apple.mobile.diagnostics_relay") (AllowUnactivatedService)
     -> 4096 B exact-ZLP TX (EntryClass=IOPlatformExpert), 65537 B bulk TX + multi-packet bulk
     RX (CurrentPlane=IOService IORegistry), and clean Goodbye
  8. Cleanly StopSession and Unpair (unless --keep-pair)
"""
from __future__ import annotations

import argparse
import base64
import datetime
import hashlib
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
import time
import uuid

USBMUXD_DEFAULT_SOCK = "/var/run/usbmuxd"
LOCKDOWN_PORT = 62078
DEFAULT_PRODUCT_ID = 0x12A8

AFC_MAGIC = b"CFA6LPAA"
AFC_HDR_STRUCT = struct.Struct("<8sQQQQ")
AFC_OP_STATUS = 0x00000001
AFC_OP_DATA = 0x00000002
AFC_OP_READ_DIR = 0x00000003
AFC_OP_REMOVE_PATH = 0x00000008
AFC_OP_GET_FILE_INFO = 0x0000000A
AFC_OP_GET_DEV_INFO = 0x0000000B
AFC_OP_FILE_OPEN = 0x0000000D
AFC_OP_FILE_OPEN_RES = 0x0000000E
AFC_OP_FILE_READ = 0x0000000F
AFC_OP_FILE_WRITE = 0x00000010
AFC_OP_FILE_CLOSE = 0x00000014

AFC_FOPEN_RDONLY = 1
AFC_FOPEN_WRONLY = 3

ZLP_TEST_SIZE = 4096    # 8 * 512 B (exact HS bulk max-packet multiple -> ZLP)
BULK_TEST_SIZE = 65537  # 128 * 512 + 1 B (multi-packet > 64 KiB + short tail)


# ---------------------------------------------------------------------------
# Pure-Python ASN.1 DER & X.509 v3 Builder (LibreSSL / OpenSSL version-agnostic)
# ---------------------------------------------------------------------------

def _der_len(n: int) -> bytes:
    if n < 0x80:
        return bytes([n])
    raw = n.to_bytes((n.bit_length() + 7) // 8, "big")
    return bytes([0x80 | len(raw)]) + raw


def _der_tlv(tag: int, body: bytes) -> bytes:
    return bytes([tag]) + _der_len(len(body)) + body


def _der_seq(*items: bytes) -> bytes:
    return _der_tlv(0x30, b"".join(items))


def _der_set(*items: bytes) -> bytes:
    return _der_tlv(0x31, b"".join(items))


def _der_int(val: int) -> bytes:
    if val == 0:
        raw = b"\x00"
    else:
        raw = val.to_bytes((val.bit_length() + 7) // 8, "big")
        if raw[0] & 0x80:
            raw = b"\x00" + raw
    return _der_tlv(0x02, raw)


def _der_bool(flag: bool) -> bytes:
    return _der_tlv(0x01, b"\xff" if flag else b"\x00")


def _der_null() -> bytes:
    return b"\x05\x00"


def _der_octets(data: bytes) -> bytes:
    return _der_tlv(0x04, data)


def _der_bitstr(data: bytes, unused_bits: int = 0) -> bytes:
    return _der_tlv(0x03, bytes([unused_bits]) + data)


def _der_oid(oid_str: str) -> bytes:
    parts = [int(p) for p in oid_str.split(".")]
    out = bytearray([parts[0] * 40 + parts[1]])
    for v in parts[2:]:
        if v == 0:
            out.append(0)
            continue
        chunks = []
        while v:
            chunks.append(v & 0x7F)
            v >>= 7
        chunks.reverse()
        for idx, c in enumerate(chunks):
            out.append(c | (0x80 if idx < len(chunks) - 1 else 0))
    return _der_tlv(0x06, bytes(out))


def _der_utf8(text: str) -> bytes:
    return _der_tlv(0x0C, text.encode("utf-8"))


def _der_utctime(dt: datetime.datetime) -> bytes:
    s = dt.strftime("%y%m%d%H%M%SZ").encode("ascii")
    return _der_tlv(0x17, s)


def _der_cn(cn: str) -> bytes:
    return _der_seq(_der_set(_der_seq(_der_oid("2.5.4.3"), _der_utf8(cn))))


def _der_ext(oid_str: str, value: bytes, critical: bool = False) -> bytes:
    parts = [_der_oid(oid_str)]
    if critical:
        parts.append(_der_bool(True))
    parts.append(_der_octets(value))
    return _der_seq(*parts)


def _der_key_usage(bits: tuple[int, ...]) -> bytes:
    # X.509 KeyUsage BIT STRING: bit 0 is MSB (0x80) of byte 0.
    max_bit = max(bits)
    nbytes = (max_bit // 8) + 1
    buf = bytearray(nbytes)
    for b in bits:
        buf[b // 8] |= 1 << (7 - (b % 8))
    unused = (nbytes * 8) - 1 - max_bit
    return _der_bitstr(bytes(buf), unused)


def _pem_encode(label: str, der: bytes) -> bytes:
    b64 = base64.encodebytes(der).decode("ascii").replace("\n", "")
    lines = [b64[i:i + 64] for i in range(0, len(b64), 64)]
    body = "\n".join(lines)
    return f"-----BEGIN {label}-----\n{body}\n-----END {label}-----\n".encode("ascii")


def _pem_decode(pem: bytes) -> tuple[str, bytes]:
    text = pem.decode("ascii", errors="strict")
    label = ""
    chunks = []
    inside = False
    for line in text.splitlines():
        s = line.strip()
        if s.startswith("-----BEGIN ") and s.endswith("-----"):
            label = s[len("-----BEGIN "):-len("-----")]
            inside = True
            continue
        if s.startswith("-----END "):
            break
        if inside and s:
            chunks.append(s)
    if not label or not chunks:
        raise ValueError("invalid PEM block")
    return label, base64.b64decode("".join(chunks))


def _rsa_spki_from_pem(pub_pem: bytes) -> tuple[bytes, bytes]:
    """Convert PKCS#1 (RSA PUBLIC KEY) or SPKI (PUBLIC KEY) PEM into (spki_der, pub_bit_bytes)."""
    label, der = _pem_decode(pub_pem)
    alg_rsa = _der_seq(_der_oid("1.2.840.113549.1.1.1"), _der_null())
    if label == "RSA PUBLIC KEY":
        return _der_seq(alg_rsa, _der_bitstr(der)), der
    if label == "PUBLIC KEY":
        # Extract inner BIT STRING bytes for SubjectKeyIdentifier (SHA-1).
        idx = der.find(b"\x03")
        if idx < 0:
            raise ValueError("SPKI missing BIT STRING")
        ln = der[idx + 1]
        if ln < 0x80:
            body_off = idx + 2
            body_len = ln
        else:
            n_oct = ln & 0x7F
            body_len = int.from_bytes(der[idx + 2:idx + 2 + n_oct], "big")
            body_off = idx + 2 + n_oct
        # Skip leading unused-bits byte (0x00).
        return der, der[body_off + 1:body_off + body_len]
    raise ValueError(f"unsupported public key PEM label: {label}")


def _openssl_run(openssl_bin: str, args: list[str], stdin_bytes: bytes | None = None) -> bytes:
    proc = subprocess.run(
        [openssl_bin] + args,
        input=stdin_bytes,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    if proc.returncode != 0:
        err = proc.stderr.decode("utf-8", errors="replace").strip()
        raise RuntimeError(f"openssl {' '.join(args[:3])} failed (rc={proc.returncode}): {err}")
    return proc.stdout


def _build_x509_v3(
    openssl_bin: str,
    signer_key_path: Path,
    serial: int,
    issuer_cn: str,
    subject_cn: str,
    spki_der: bytes,
    pub_bit_bytes: bytes,
    root_ski: bytes | None,
    is_ca: bool,
    valid_days: int,
) -> bytes:
    now = datetime.datetime.now(datetime.timezone.utc)
    not_before = now - datetime.timedelta(days=1)
    not_after = now + datetime.timedelta(days=valid_days)

    sig_alg = _der_seq(_der_oid("1.2.840.113549.1.1.11"), _der_null())  # sha256WithRSAEncryption
    ski_digest = hashlib.sha1(pub_bit_bytes).digest()

    exts = []
    if is_ca:
        exts.append(_der_ext("2.5.29.19", _der_seq(_der_bool(True)), critical=True))
        exts.append(_der_ext("2.5.29.14", _der_octets(ski_digest), critical=False))
        exts.append(_der_ext("2.5.29.15", _der_key_usage((0, 5, 6)), critical=True))
    else:
        exts.append(_der_ext("2.5.29.19", _der_seq(), critical=True))
        exts.append(_der_ext("2.5.29.15", _der_key_usage((0, 2)), critical=True))
        exts.append(_der_ext(
            "2.5.29.37",
            _der_seq(_der_oid("1.3.6.1.5.5.7.3.1"), _der_oid("1.3.6.1.5.5.7.3.2")),
            critical=False,
        ))
        exts.append(_der_ext("2.5.29.14", _der_octets(ski_digest), critical=False))
        if root_ski is not None:
            exts.append(_der_ext("2.5.29.35", _der_seq(_der_tlv(0x80, root_ski)), critical=False))

    tbs = _der_seq(
        _der_tlv(0xA0, _der_int(2)),  # v3
        _der_int(serial),
        sig_alg,
        _der_cn(issuer_cn),
        _der_seq(_der_utctime(not_before), _der_utctime(not_after)),
        _der_cn(subject_cn),
        spki_der,
        _der_tlv(0xA3, _der_seq(*exts)),
    )
    sig = _openssl_run(openssl_bin, ["dgst", "-sha256", "-sign", str(signer_key_path)], stdin_bytes=tbs)
    cert_der = _der_seq(tbs, sig_alg, _der_bitstr(sig))
    return _pem_encode("CERTIFICATE", cert_der)


def generate_pairing_bundle(
    work_dir: Path,
    device_pub_pem: bytes,
    openssl_bin: str = "/usr/bin/openssl",
    valid_days: int = 365,
) -> dict[str, object]:
    """Generate ephemeral Root/Host RSA-2048 keys and Root/Host/Device X.509 v3 certs."""
    root_key_path = work_dir / "root.key"
    host_key_path = work_dir / "host.key"
    root_cert_path = work_dir / "root.crt"
    host_cert_path = work_dir / "host.crt"
    dev_cert_path = work_dir / "device.crt"

    root_key_pem = _openssl_run(openssl_bin, ["genrsa", "2048"])
    host_key_pem = _openssl_run(openssl_bin, ["genrsa", "2048"])
    root_key_path.write_bytes(root_key_pem)
    host_key_path.write_bytes(host_key_pem)
    os.chmod(root_key_path, 0o600)
    os.chmod(host_key_path, 0o600)

    root_pub_pem = _openssl_run(openssl_bin, ["rsa", "-in", str(root_key_path), "-pubout"])
    host_pub_pem = _openssl_run(openssl_bin, ["rsa", "-in", str(host_key_path), "-pubout"])

    root_spki, root_bits = _rsa_spki_from_pem(root_pub_pem)
    host_spki, host_bits = _rsa_spki_from_pem(host_pub_pem)
    dev_spki, dev_bits = _rsa_spki_from_pem(device_pub_pem)
    root_ski = hashlib.sha1(root_bits).digest()

    root_cert_pem = _build_x509_v3(
        openssl_bin, root_key_path, 1, "S8VerifyRoot", "S8VerifyRoot",
        root_spki, root_bits, None, is_ca=True, valid_days=valid_days,
    )
    host_cert_pem = _build_x509_v3(
        openssl_bin, root_key_path, 2, "S8VerifyRoot", "S8VerifyHost",
        host_spki, host_bits, root_ski, is_ca=False, valid_days=valid_days,
    )
    dev_cert_pem = _build_x509_v3(
        openssl_bin, root_key_path, 3, "S8VerifyRoot", "S8VerifyDevice",
        dev_spki, dev_bits, root_ski, is_ca=False, valid_days=valid_days,
    )
    root_cert_path.write_bytes(root_cert_pem)
    host_cert_path.write_bytes(host_cert_pem)
    dev_cert_path.write_bytes(dev_cert_pem)

    return {
        "HostID": str(uuid.uuid4()).upper(),
        "SystemBUID": str(uuid.uuid4()).upper(),
        "RootCertificate": root_cert_pem,
        "HostCertificate": host_cert_pem,
        "DeviceCertificate": dev_cert_pem,
        "root_cert_path": root_cert_path,
        "host_cert_path": host_cert_path,
        "host_key_path": host_key_path,
        "dev_cert_path": dev_cert_path,
    }


# ---------------------------------------------------------------------------
# Socket Framing Helpers (usbmuxd, lockdownd, AFC)
# ---------------------------------------------------------------------------

def _recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise EOFError(f"unexpected EOF after {len(buf)}/{n} bytes")
        buf.extend(chunk)
    return bytes(buf)


class UsbmuxClient:
    def __init__(self, sock_path: str = USBMUXD_DEFAULT_SOCK, timeout: float = 15.0):
        self.sock_path = sock_path
        self.timeout = timeout
        self._tag = 1

    def _open(self) -> socket.socket:
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(self.timeout)
        s.connect(self.sock_path)
        return s

    def _rpc(self, sock: socket.socket, payload: dict) -> dict:
        body = plistlib.dumps(payload, fmt=plistlib.FMT_XML)
        tag = self._tag
        self._tag += 1
        hdr = struct.pack("<IIII", 16 + len(body), 1, 8, tag)
        sock.sendall(hdr + body)
        rhdr = _recv_exact(sock, 16)
        rlen, _rver, _rmsg, _rtag = struct.unpack("<IIII", rhdr)
        if rlen < 16 or rlen > (4 * 1024 * 1024):
            raise RuntimeError(f"invalid usbmuxd packet length {rlen}")
        rbody = _recv_exact(sock, rlen - 16)
        return plistlib.loads(rbody)

    def list_devices(self) -> list[dict]:
        s = self._open()
        try:
            rsp = self._rpc(s, {
                "MessageType": "ListDevices",
                "ProgName": "s8-usb-d2-verify",
                "ClientVersionString": "1.0",
            })
            return list(rsp.get("DeviceList", []))
        finally:
            s.close()

    def wait_for_usb_device(self, product_id: int | None, timeout_s: float) -> dict:
        deadline = time.monotonic() + timeout_s
        while True:
            for dev in self.list_devices():
                props = dev.get("Properties", {})
                if props.get("ConnectionType") != "USB":
                    continue
                if product_id is not None and props.get("ProductID") != product_id:
                    continue
                return dev
            if time.monotonic() >= deadline:
                raise TimeoutError(f"no USB device found on {self.sock_path} within {timeout_s:.1f}s")
            time.sleep(0.5)

    def connect(self, device_id: int, port: int) -> socket.socket:
        s = self._open()
        try:
            rsp = self._rpc(s, {
                "MessageType": "Connect",
                "DeviceID": int(device_id),
                "PortNumber": socket.htons(int(port)),
                "ProgName": "s8-usb-d2-verify",
                "ClientVersionString": "1.0",
            })
            num = rsp.get("Number", -1)
            if num != 0:
                raise RuntimeError(f"usbmuxd Connect(dev={device_id}, port={port}) failed: {rsp}")
            return s
        except Exception:
            s.close()
            raise


class LockdownClient:
    def __init__(self, sock: socket.socket, label: str = "s8-usb-d2-verify"):
        self.sock = sock
        self.label = label

    def request(self, payload: dict) -> dict:
        req = dict(payload)
        req.setdefault("Label", self.label)
        raw = plistlib.dumps(req, fmt=plistlib.FMT_XML)
        self.sock.sendall(struct.pack(">I", len(raw)) + raw)
        rlen = struct.unpack(">I", _recv_exact(self.sock, 4))[0]
        if rlen == 0 or rlen > (4 * 1024 * 1024):
            raise RuntimeError(f"invalid lockdownd frame length {rlen}")
        return plistlib.loads(_recv_exact(self.sock, rlen))

    def query_type(self) -> str:
        rsp = self.request({"Request": "QueryType"})
        if "Error" in rsp:
            raise RuntimeError(f"QueryType error: {rsp['Error']}")
        return str(rsp.get("Type", ""))

    def get_value(self, key: str):
        rsp = self.request({"Request": "GetValue", "Key": key})
        if "Error" in rsp:
            raise RuntimeError(f"GetValue({key}) error: {rsp['Error']}")
        return rsp.get("Value")

    def pair(self, bundle: dict[str, object], timeout_s: float, poll_s: float) -> dict:
        pair_record = {
            "DeviceCertificate": bundle["DeviceCertificate"],
            "HostCertificate": bundle["HostCertificate"],
            "RootCertificate": bundle["RootCertificate"],
            "HostID": bundle["HostID"],
            "SystemBUID": bundle["SystemBUID"],
        }
        deadline = time.monotonic() + timeout_s
        prompt_announced = False
        while True:
            rsp = self.request({
                "Request": "Pair",
                "PairRecord": pair_record,
                "ProtocolVersion": "2",
                "PairingOptions": {"ExtendedPairingErrors": True},
            })
            err = rsp.get("Error")
            if not err:
                return rsp
            if err == "UserDeniedPairing":
                raise RuntimeError("Pair rejected: UserDeniedPairing")
            if err in ("PairingDialogResponsePending", "PasswordProtected"):
                if not prompt_announced:
                    tag = "TRUST_DIALOG_PENDING" if err == "PairingDialogResponsePending" else "DEVICE_LOCKED_PENDING"
                    print(f"[s8-d2] {tag} (waiting up to {timeout_s:.0f}s for Trust/unlock)", flush=True)
                    prompt_announced = True
                if time.monotonic() >= deadline:
                    raise TimeoutError(f"Pair timed out waiting for user action (last error: {err})")
                time.sleep(poll_s)
                continue
            raise RuntimeError(f"Pair failed: {err}")

    def start_session(self, bundle: dict[str, object], ssl_ctx: ssl.SSLContext) -> str:
        rsp = self.request({
            "Request": "StartSession",
            "HostID": bundle["HostID"],
            "SystemBUID": bundle["SystemBUID"],
        })
        if "Error" in rsp:
            raise RuntimeError(f"StartSession error: {rsp['Error']}")
        session_id = str(rsp.get("SessionID", ""))
        if rsp.get("EnableSessionSSL"):
            self.sock = ssl_ctx.wrap_socket(self.sock, server_side=False)
        return session_id

    def start_service(self, service: str) -> tuple[int, bool]:
        rsp = self.request({"Request": "StartService", "Service": service})
        if "Error" in rsp:
            raise RuntimeError(f"StartService({service}) error: {rsp['Error']}")
        return int(rsp["Port"]), bool(rsp.get("EnableServiceSSL", False))

    def stop_session(self, session_id: str) -> None:
        if not session_id:
            return
        try:
            self.request({"Request": "StopSession", "SessionID": session_id})
        except Exception:
            pass

    def unpair(self, bundle: dict[str, object]) -> None:
        pair_record = {
            "DeviceCertificate": bundle["DeviceCertificate"],
            "HostCertificate": bundle["HostCertificate"],
            "RootCertificate": bundle["RootCertificate"],
            "HostID": bundle["HostID"],
            "SystemBUID": bundle["SystemBUID"],
        }
        try:
            self.request({"Request": "Unpair", "PairRecord": pair_record})
        except Exception:
            pass

    def close(self) -> None:
        try:
            self.sock.close()
        except Exception:
            pass


class AfcClient:
    def __init__(self, sock: socket.socket):
        self.sock = sock
        self._pkt_num = 1

    def _send(self, op: int, hdr_payload: bytes, data_payload: bytes = b"") -> int:
        pnum = self._pkt_num
        self._pkt_num += 1
        this_len = AFC_HDR_STRUCT.size + len(hdr_payload)
        entire_len = this_len + len(data_payload)
        hdr = AFC_HDR_STRUCT.pack(AFC_MAGIC, entire_len, this_len, pnum, op)
        self.sock.sendall(hdr + hdr_payload + data_payload)
        return pnum

    def _recv(self) -> tuple[int, int, bytes]:
        raw_hdr = _recv_exact(self.sock, AFC_HDR_STRUCT.size)
        magic, entire_len, this_len, pnum, op = AFC_HDR_STRUCT.unpack(raw_hdr)
        if magic != AFC_MAGIC:
            raise RuntimeError(f"bad AFC magic: {magic!r}")
        if entire_len < AFC_HDR_STRUCT.size or this_len < AFC_HDR_STRUCT.size or entire_len > (16 * 1024 * 1024):
            raise RuntimeError(f"bad AFC lengths: entire={entire_len} this={this_len}")
        payload = _recv_exact(self.sock, entire_len - AFC_HDR_STRUCT.size)
        return pnum, op, payload

    def _expect_status_ok(self, op_name: str) -> None:
        _pnum, op, payload = self._recv()
        if op != AFC_OP_STATUS or len(payload) < 8:
            raise RuntimeError(f"AFC {op_name}: expected STATUS, got op={op:#x} len={len(payload)}")
        code = struct.unpack_from("<Q", payload, 0)[0]
        if code != 0:
            raise RuntimeError(f"AFC {op_name} failed with status {code}")

    def get_device_info(self) -> dict[str, str]:
        self._send(AFC_OP_GET_DEV_INFO, b"")
        _pnum, op, payload = self._recv()
        if op != AFC_OP_DATA:
            raise RuntimeError(f"AFC GetDeviceInfo returned op={op:#x}")
        parts = [p.decode("utf-8", errors="replace") for p in payload.split(b"\x00") if p]
        return {parts[i]: parts[i + 1] for i in range(0, len(parts) - 1, 2)}

    def read_dir(self, path: str) -> list[str]:
        self._send(AFC_OP_READ_DIR, path.encode("utf-8") + b"\x00")
        _pnum, op, payload = self._recv()
        if op != AFC_OP_DATA:
            raise RuntimeError(f"AFC ReadDir({path}) returned op={op:#x}")
        return [p.decode("utf-8", errors="replace") for p in payload.split(b"\x00") if p]

    def get_file_info(self, path: str) -> dict[str, str]:
        self._send(AFC_OP_GET_FILE_INFO, path.encode("utf-8") + b"\x00")
        _pnum, op, payload = self._recv()
        if op != AFC_OP_DATA:
            raise RuntimeError(f"AFC GetFileInfo({path}) returned op={op:#x}")
        parts = [p.decode("utf-8", errors="replace") for p in payload.split(b"\x00") if p]
        return {parts[i]: parts[i + 1] for i in range(0, len(parts) - 1, 2)}

    def file_open(self, path: str, mode: int) -> int:
        self._send(AFC_OP_FILE_OPEN, struct.pack("<Q", mode) + path.encode("utf-8") + b"\x00")
        _pnum, op, payload = self._recv()
        if op != AFC_OP_FILE_OPEN_RES or len(payload) < 8:
            raise RuntimeError(f"AFC FileOpen({path}) returned op={op:#x} len={len(payload)}")
        return struct.unpack_from("<Q", payload, 0)[0]

    def file_write(self, handle: int, data: bytes) -> None:
        self._send(AFC_OP_FILE_WRITE, struct.pack("<Q", handle), data)
        self._expect_status_ok("FileWrite")

    def file_read(self, handle: int, max_len: int) -> bytes:
        self._send(AFC_OP_FILE_READ, struct.pack("<QQ", handle, max_len))
        _pnum, op, payload = self._recv()
        if op == AFC_OP_STATUS:
            code = struct.unpack_from("<Q", payload, 0)[0] if len(payload) >= 8 else -1
            if code == 0:
                return b""
            raise RuntimeError(f"AFC FileRead error status={code}")
        if op != AFC_OP_DATA:
            raise RuntimeError(f"AFC FileRead returned op={op:#x}")
        return payload

    def file_close(self, handle: int) -> None:
        self._send(AFC_OP_FILE_CLOSE, struct.pack("<Q", handle))
        self._expect_status_ok("FileClose")

    def remove_path(self, path: str) -> None:
        self._send(AFC_OP_REMOVE_PATH, path.encode("utf-8") + b"\x00")
        self._expect_status_ok(f"RemovePath({path})")

    def roundtrip_verify(self, remote_path: str, data: bytes) -> str:
        want_sha = hashlib.sha256(data).hexdigest()
        h = self.file_open(remote_path, AFC_FOPEN_WRONLY)
        write_ok = False
        try:
            off = 0
            while off < len(data):
                chunk = data[off:off + 32768]
                self.file_write(h, chunk)
                off += len(chunk)
            write_ok = True
        finally:
            try:
                self.file_close(h)
            except Exception:
                # Preserve the original FileWrite error if afcd closed the socket without draining.
                if write_ok:
                    raise

        got = bytearray()
        try:
            h = self.file_open(remote_path, AFC_FOPEN_RDONLY)
            read_ok = False
            try:
                while len(got) < len(data):
                    chunk = self.file_read(h, min(32768, len(data) - len(got)))
                    if not chunk:
                        break
                    got.extend(chunk)
                read_ok = True
            finally:
                try:
                    self.file_close(h)
                except Exception:
                    if read_ok:
                        raise
        finally:
            try:
                self.remove_path(remote_path)
            except Exception:
                pass

        if len(got) != len(data):
            raise RuntimeError(f"AFC roundtrip length mismatch for {remote_path}: got {len(got)} want {len(data)}")
        got_sha = hashlib.sha256(bytes(got)).hexdigest()
        if got_sha != want_sha:
            raise RuntimeError(f"AFC roundtrip SHA-256 mismatch for {remote_path}: got {got_sha} want {want_sha}")
        return got_sha

    def close(self) -> None:
        try:
            self.sock.close()
        except Exception:
            pass


def build_padded_xml_plist(payload: dict, total_wire_bytes: int) -> bytes:
    """Serialize an XML plist padded with valid XML whitespace so 4 + len(xml) == total_wire_bytes."""
    raw = plistlib.dumps(payload, fmt=plistlib.FMT_XML)
    target_xml = total_wire_bytes - 4
    pad = target_xml - len(raw)
    if pad < 0:
        raise ValueError(f"plist already {len(raw) + 4} B, exceeds target {total_wire_bytes} B")
    marker = b"</plist>"
    idx = raw.rfind(marker)
    if idx < 0:
        raise ValueError("missing </plist> closing tag")
    padded = raw[:idx] + (b" " * pad) + raw[idx:]
    if len(padded) + 4 != total_wire_bytes:
        raise AssertionError("padded plist wire length mismatch")
    return padded


class DiagnosticsRelayClient:
    """Client for stock com.apple.mobile.diagnostics_relay (AllowUnactivatedService=true)."""

    MAX_RX_FRAME = 32 * 1024 * 1024

    def __init__(self, sock: socket.socket):
        self.sock = sock

    def request(self, payload: dict, pad_wire_bytes: int | None = None) -> tuple[dict, int, int, str]:
        if pad_wire_bytes is not None:
            raw = build_padded_xml_plist(payload, pad_wire_bytes)
        else:
            raw = plistlib.dumps(payload, fmt=plistlib.FMT_XML)
        frame = struct.pack(">I", len(raw)) + raw
        self.sock.sendall(frame)
        rlen = struct.unpack(">I", _recv_exact(self.sock, 4))[0]
        if rlen == 0 or rlen > self.MAX_RX_FRAME:
            raise RuntimeError(f"invalid diagnostics_relay frame length {rlen}")
        rbody = _recv_exact(self.sock, rlen)
        rsp = plistlib.loads(rbody)
        if not isinstance(rsp, dict):
            raise RuntimeError(f"unexpected diagnostics_relay response type: {type(rsp).__name__}")
        return rsp, len(frame), 4 + rlen, hashlib.sha256(rbody).hexdigest()

    def verify_zlp_and_bulk(self) -> dict[str, object]:
        # 1. Exact 4096 B (8 * 512 B HS MPS -> ZLP) bulk-OUT request against live IOPlatformExpert entry.
        rsp_zlp, zlp_tx, zlp_rx, _ = self.request(
            {"Request": "IORegistry", "EntryClass": "IOPlatformExpert"},
            pad_wire_bytes=ZLP_TEST_SIZE,
        )
        if rsp_zlp.get("Status") != "Success":
            raise RuntimeError(f"diagnostics_relay IORegistry(IOPlatformExpert) failed: {rsp_zlp.get('Status')!r}")
        diag_zlp = rsp_zlp.get("Diagnostics")
        if not isinstance(diag_zlp, dict) or not isinstance(diag_zlp.get("IORegistry"), dict):
            raise RuntimeError("diagnostics_relay ZLP response missing Diagnostics.IORegistry dict")

        # 2. Multi-TRB 65537 B (> 64 KiB + short tail) bulk-OUT + full IOService plane bulk-IN.
        rsp_bulk, bulk_tx, bulk_rx, bulk_rx_sha = self.request(
            {"Request": "IORegistry", "CurrentPlane": "IOService"},
            pad_wire_bytes=BULK_TEST_SIZE,
        )
        if rsp_bulk.get("Status") != "Success":
            raise RuntimeError(f"diagnostics_relay IORegistry(IOService) failed: {rsp_bulk.get('Status')!r}")
        diag_bulk = rsp_bulk.get("Diagnostics")
        if not isinstance(diag_bulk, dict) or not isinstance(diag_bulk.get("IORegistry"), dict):
            raise RuntimeError("diagnostics_relay bulk response missing Diagnostics.IORegistry dict")
        if bulk_rx < ZLP_TEST_SIZE:
            raise RuntimeError(f"diagnostics_relay IOService response too small ({bulk_rx} B < {ZLP_TEST_SIZE} B)")

        # 3. Clean Goodbye handshake.
        rsp_bye, _, _, _ = self.request({"Request": "Goodbye"})
        if rsp_bye.get("Status") != "Success":
            raise RuntimeError(f"diagnostics_relay Goodbye failed: {rsp_bye.get('Status')!r}")

        return {
            "diag_zlp_tx_bytes": zlp_tx,
            "diag_zlp_rx_bytes": zlp_rx,
            "diag_bulk_tx_bytes": bulk_tx,
            "diag_ioreg_rx_bytes": bulk_rx,
            "diag_ioreg_rx_sha256": bulk_rx_sha,
        }

    def close(self) -> None:
        try:
            self.sock.close()
        except Exception:
            pass


def build_tls_context(bundle: dict[str, object]) -> ssl.SSLContext:
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    ctx.check_hostname = False
    ctx.verify_mode = ssl.CERT_REQUIRED
    ctx.minimum_version = ssl.TLSVersion.TLSv1_2
    ctx.load_verify_locations(cafile=str(bundle["root_cert_path"]))
    ctx.load_cert_chain(certfile=str(bundle["host_cert_path"]), keyfile=str(bundle["host_key_path"]))
    return ctx


def make_deterministic_payload(size: int, seed: int) -> bytes:
    # Fast deterministic non-trivial pattern for bulk/ZLP integrity checks.
    out = bytearray(size)
    x = seed & 0xFFFFFFFF
    for i in range(size):
        x = (x * 1664525 + 1013904223) & 0xFFFFFFFF
        out[i] = (x >> 24) & 0xFF
    return bytes(out)


def run_d2_verification(args: argparse.Namespace) -> dict[str, object]:
    mux = UsbmuxClient(args.usbmuxd_sock, timeout=args.io_timeout)
    dev = mux.wait_for_usb_device(args.product_id, args.wait_device)
    props = dev.get("Properties", {})
    dev_id = int(dev["DeviceID"])
    pid = int(props.get("ProductID", 0))
    speed = int(props.get("ConnectionSpeed", 0))
    print(f"[s8-d2] USB device enumerated: DeviceID={dev_id} ProductID={pid:#06x} Speed={speed}", flush=True)

    ld_sock = mux.connect(dev_id, LOCKDOWN_PORT)
    ld = LockdownClient(ld_sock)
    summary: dict[str, object] = {
        "product_id": pid,
        "connection_speed": speed,
        "query_type": "",
        "device_class": "",
        "product_type": "",
        "product_version": "",
        "build_version": "",
        "activation_state": "",
        "device_pubkey_bytes": 0,
        "paired": False,
        "escrow_bag_bytes": 0,
        "tls_version": "",
        "afc_port": 0,
        "afc_root_entries": 0,
        "afc_root_ifmt": "",
        "afc_rw_mode": "",
        "afc_zlp_4096_sha256": "",
        "afc_bulk_65537_sha256": "",
        "diag_port": 0,
        "diag_zlp_tx_bytes": 0,
        "diag_zlp_rx_bytes": 0,
        "diag_bulk_tx_bytes": 0,
        "diag_ioreg_rx_bytes": 0,
        "diag_ioreg_rx_sha256": "",
    }

    session_id = ""
    bundle: dict[str, object] | None = None
    with tempfile.TemporaryDirectory(prefix="s8-d2-certs-") as td:
        os.chmod(td, 0o700)
        try:
            qtype = ld.query_type()
            summary["query_type"] = qtype
            if qtype != "com.apple.mobile.lockdown":
                raise RuntimeError(f"unexpected QueryType: {qtype!r}")
            for field, key in (
                ("device_class", "DeviceClass"),
                ("product_type", "ProductType"),
                ("product_version", "ProductVersion"),
                ("build_version", "BuildVersion"),
            ):
                summary[field] = str(ld.get_value(key) or "")
            try:
                summary["activation_state"] = str(ld.get_value("ActivationState") or "")
            except RuntimeError:
                summary["activation_state"] = ""
            dev_pub = ld.get_value("DevicePublicKey")
            if not isinstance(dev_pub, (bytes, bytearray)) or len(dev_pub) < 64:
                raise RuntimeError("missing or invalid DevicePublicKey")
            summary["device_pubkey_bytes"] = len(dev_pub)
            print(
                f"[s8-d2] lockdownd {summary['product_type']} {summary['product_version']} "
                f"({summary['build_version']}), ActivationState={summary['activation_state'] or 'unknown'}, "
                f"DevicePublicKey={len(dev_pub)} B",
                flush=True,
            )

            bundle = generate_pairing_bundle(
                Path(td), bytes(dev_pub), openssl_bin=args.openssl, valid_days=args.cert_days,
            )
            pair_rsp = ld.pair(bundle, timeout_s=args.pair_timeout, poll_s=args.pair_poll)
            summary["paired"] = True
            escrow = pair_rsp.get("EscrowBag")
            summary["escrow_bag_bytes"] = len(escrow) if isinstance(escrow, (bytes, bytearray)) else 0
            print(f"[s8-d2] Pair PASS (EscrowBag={summary['escrow_bag_bytes']} B)", flush=True)

            ssl_ctx = build_tls_context(bundle)
            session_id = ld.start_session(bundle, ssl_ctx)
            tls_ver = ld.sock.version() if isinstance(ld.sock, ssl.SSLSocket) else "plaintext"
            summary["tls_version"] = str(tls_ver)
            print(f"[s8-d2] StartSession PASS (tls={tls_ver})", flush=True)

            afc_port, afc_ssl = ld.start_service("com.apple.afc")
            summary["afc_port"] = afc_port
            print(f"[s8-d2] StartService(com.apple.afc) PASS (port={afc_port}, ssl={afc_ssl})", flush=True)

            afc_sock = mux.connect(dev_id, afc_port)
            if afc_ssl:
                afc_sock = ssl_ctx.wrap_socket(afc_sock, server_side=False)
            afc = AfcClient(afc_sock)
            try:
                info = afc.get_device_info()
                entries = afc.read_dir("/")
                root_stat = afc.get_file_info("/")
                summary["afc_root_entries"] = len(entries)
                summary["afc_root_ifmt"] = root_stat.get("st_ifmt", "")
                summary["afc_model"] = info.get("Model", "")
                print(
                    f"[s8-d2] AFC info Model={info.get('Model', '?')}, "
                    f"root_entries={len(entries)}, root_ifmt={summary['afc_root_ifmt']}",
                    flush=True,
                )

                activated = summary["activation_state"] in ("Activated", "FactoryActivated")
                if activated:
                    summary["afc_rw_mode"] = "rw_roundtrip"
                    zlp_data = make_deterministic_payload(ZLP_TEST_SIZE, 0x5A4C5001)
                    zlp_sha = afc.roundtrip_verify("/s8-d2-zlp-4096.tmp", zlp_data)
                    summary["afc_zlp_4096_sha256"] = zlp_sha
                    print(f"[s8-d2] AFC ZLP 4096 B roundtrip PASS (sha256={zlp_sha[:16]}...)", flush=True)

                    bulk_data = make_deterministic_payload(BULK_TEST_SIZE, 0x42554C4B)
                    bulk_sha = afc.roundtrip_verify("/s8-d2-bulk-65537.tmp", bulk_data)
                    summary["afc_bulk_65537_sha256"] = bulk_sha
                    print(f"[s8-d2] AFC bulk 65537 B roundtrip PASS (sha256={bulk_sha[:16]}...)", flush=True)
                else:
                    summary["afc_rw_mode"] = "ro_unactivated"
                    print(
                        f"[s8-d2] AFC FileWrite skipped (ActivationState={summary['activation_state'] or 'unknown'}; "
                        f"stock libafc.dylib blocks FileWrite when unactivated)",
                        flush=True,
                    )
            finally:
                afc.close()

            diag_port, diag_ssl = ld.start_service("com.apple.mobile.diagnostics_relay")
            summary["diag_port"] = diag_port
            print(
                f"[s8-d2] StartService(com.apple.mobile.diagnostics_relay) PASS "
                f"(port={diag_port}, ssl={diag_ssl})",
                flush=True,
            )
            diag_sock = mux.connect(dev_id, diag_port)
            if diag_ssl:
                diag_sock = ssl_ctx.wrap_socket(diag_sock, server_side=False)
            diag = DiagnosticsRelayClient(diag_sock)
            try:
                diag_res = diag.verify_zlp_and_bulk()
                summary.update(diag_res)
                print(
                    f"[s8-d2] DiagnosticsRelay ZLP/Bulk PASS "
                    f"(zlp_tx={diag_res['diag_zlp_tx_bytes']} B, "
                    f"bulk_tx={diag_res['diag_bulk_tx_bytes']} B, "
                    f"ioreg_rx={diag_res['diag_ioreg_rx_bytes']} B, "
                    f"sha256={str(diag_res['diag_ioreg_rx_sha256'])[:16]}...)",
                    flush=True,
                )
            finally:
                diag.close()
        finally:
            if session_id:
                ld.stop_session(session_id)
            ld.close()
            if bundle is not None and summary["paired"] and not args.keep_pair:
                # Real iOS lockdownd tears down TLS after StopSession; send Unpair on a fresh connection.
                try:
                    unpair_ld = LockdownClient(mux.connect(dev_id, LOCKDOWN_PORT))
                    try:
                        unpair_ld.unpair(bundle)
                    finally:
                        unpair_ld.close()
                except Exception:
                    pass

    return summary


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="S8 Stage D2-Full USB verification over usbmuxd")
    ap.add_argument("--usbmuxd-sock", default=USBMUXD_DEFAULT_SOCK, help="usbmuxd Unix socket path")
    ap.add_argument("--product-id", type=lambda s: int(s, 0), default=DEFAULT_PRODUCT_ID, help="USB PID (default 0x12a8)")
    ap.add_argument("--wait-device", type=float, default=30.0, help="seconds to wait for USB device")
    ap.add_argument("--pair-timeout", type=float, default=45.0, help="seconds to wait for Trust/Pair")
    ap.add_argument("--pair-poll", type=float, default=1.0, help="seconds between Pair retries")
    ap.add_argument("--io-timeout", type=float, default=15.0, help="per-socket I/O timeout seconds")
    ap.add_argument("--cert-days", type=int, default=365, help="ephemeral certificate validity days")
    ap.add_argument("--openssl", default="/usr/bin/openssl", help="openssl binary (LibreSSL or OpenSSL)")
    ap.add_argument("--keep-pair", action="store_true", help="keep pairing record instead of calling Unpair")
    ap.add_argument("--json-out", default="", help="optional path to write sanitized JSON summary")
    args = ap.parse_args(argv)

    summary = run_d2_verification(args)
    if args.json_out:
        Path(args.json_out).write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n")
    print("[s8-d2] PASS: D2-Full (QueryType -> GetValue -> Pair -> StartSession TLS -> AFC -> DiagnosticsRelay ZLP/Bulk)", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
