#!/usr/bin/env python3
"""Check resealing inputs before the boot-image writer can create an output."""
import importlib.util
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib

ROOT = Path(__file__).resolve().parents[2]
TOOL = ROOT / 'tools/reseal-loader-img.py'
sys.path.insert(0, str(TOOL.parent))
spec = importlib.util.spec_from_file_location('reseal', TOOL)
reseal = importlib.util.module_from_spec(spec)
spec.loader.exec_module(reseal)


def payload(entries):
    body = b''
    for name, data in entries:
        body += struct.pack('<16sII', name, len(data), 0) + data + bytes(-len(data) % 16)
    body += bytes(24)
    return b'XNUP' + struct.pack('<I', len(body)) + body


class ContainerTests(unittest.TestCase):
    def test_direct_standalone(self):
        reseal.validate_container(payload([(b'loader.efi', b'efi'), (b'kernel', b'kernel'),
                                           (b'ramdisk', b'helper'), (b'rdimage', b'boot')]))

    def test_debug_loader(self):
        reseal.validate_container(payload([(b'loader.efi', b'efi'), (b'usb', b'1\0')]))

    def test_nested_compression(self):
        with self.assertRaisesRegex(ValueError, 'payload.lz4 is unsupported'):
            reseal.validate_container(payload([(b'loader.efi', b'efi'), (b'payload.lz4', b'lz4')]))

    def test_incomplete_or_extra_bytes(self):
        original = payload([(b'kernel', b'kernel')])
        for changed in (b'', b'XNUP', original[:-1], original + b'\0'):
            with self.subTest(length=len(changed)), self.assertRaises(ValueError):
                reseal.validate_container(changed)

    def test_bad_entry(self):
        original = bytearray(payload([(b'kernel', b'kernel')]))
        for offset, value in ((8, b'x' * 16), (24, struct.pack('<I', 4096)),
                              (28, b'\1'), (38, b'\1')):
            changed = bytearray(original)
            changed[offset:offset + len(value)] = value
            with self.subTest(offset=offset), self.assertRaises(ValueError):
                reseal.validate_container(changed)

    def test_bad_terminator(self):
        original = payload([(b'kernel', b'kernel')])
        for body in (original[8:-24], original[8:-1] + b'\1', original[8:] + bytes(24)):
            with self.subTest(size=len(body)), self.assertRaises(ValueError):
                reseal.validate_container(b'XNUP' + struct.pack('<I', len(body)) + body)

    def test_cli_rejects_before_output(self):
        with tempfile.TemporaryDirectory(prefix='reseal-test-') as directory:
            root = Path(directory)
            reference = root / 'reference.img'
            compressed = zlib.compressobj(wbits=31)
            kernel = compressed.compress(b'shim' + payload([(b'loader.efi', b'efi')])) + compressed.flush()
            header = bytearray(4096)
            header[:8] = b'ANDROID!'
            struct.pack_into('<I', header, 8, len(kernel))
            struct.pack_into('<II', header, 0x24, 4096, 1)
            reference.write_bytes(header + kernel)
            nested = root / 'nested.bin'
            nested.write_bytes(payload([(b'payload.lz4', b'lz4')]))
            output = root / 'output.img'
            output.write_bytes(b'preserve-existing-output')
            result = subprocess.run([sys.executable, str(TOOL), str(reference), str(nested),
                                     '-o', str(output)], capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('payload.lz4 is unsupported', result.stderr)
            self.assertEqual(output.read_bytes(), b'preserve-existing-output')

    def test_reseal_unmarked_v3_reference_preserves_os_and_adds_marker(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            original = payload([(b'loader.efi', b'legacy')])
            gzip = zlib.compressobj(wbits=31)
            (root / 'kernel').write_bytes(gzip.compress(b'shim' + original) + gzip.flush() + b'DTB')
            (root / 'rd').write_bytes(b'ramdisk')
            reference = root / 'v3.img'
            subprocess.run([sys.executable, reseal.MKBOOTIMG, '--kernel', root / 'kernel', '--ramdisk', root / 'rd',
                            '--header_version', '3', '--os_version', '17.1.2', '--os_patch_level', '2026-12',
                            '-o', reference], check=True)
            with self.assertRaisesRegex(ValueError, 'marker'):
                reseal.parse_header(reference.read_bytes()[:8192], reference.stat().st_size)
            layout, *_ = reseal.split(reference)
            (root / 'payload').write_bytes(payload([(b'loader.efi', b'new')]))
            output = root / 'boot.img'
            subprocess.run([sys.executable, TOOL, reference, root / 'payload', '-o', output],
                           check=True, capture_output=True)
            with output.open('rb') as stream:
                modern = reseal.parse_header(stream.read(8192), output.stat().st_size)
            self.assertEqual((modern.version, modern.os_version), (3, layout.os_version))
            self.assertEqual(reseal.split(output)[1:], (b'shim', b'DTB', b'ramdisk'))

    def test_output_fills_the_partition_with_a_footer(self):
        """The image ends in its own AVB footer and is a valid REFERENCE in turn (the release's loader shell)."""
        with tempfile.TemporaryDirectory(prefix='reseal-test-') as directory:
            root = Path(directory)
            compressed = zlib.compressobj(wbits=31)
            (root / 'kernel').write_bytes(compressed.compress(b'shim' + payload([(b'loader.efi', b'efi')])) +
                                          compressed.flush() + b'DTB')
            (root / 'ramdisk').write_bytes(b'ramdisk')
            subprocess.run([sys.executable, reseal.MKBOOTIMG, '--kernel', str(root / 'kernel'), '--ramdisk',
                            str(root / 'ramdisk'), '--header_version', '1', '-o', str(root / 'reference.img')],
                           check=True)
            (root / 'payload.bin').write_bytes(payload([(b'loader.efi', b'new efi'), (b'kernel', b'kernel')]))
            output = root / 'boot.img'
            for version in (1, 3, 4):
                with self.subTest(version=version):
                    subprocess.run([sys.executable, str(TOOL), str(root / 'reference.img'), str(root / 'payload.bin'),
                                    '--header-version', str(version), '-o', str(output)], check=True, capture_output=True)
                    self.assertEqual(output.stat().st_size, reseal.BOOT_PARTITION_BYTES)
                    with output.open('rb') as image:
                        layout = reseal.parse_header(image.read(8192), output.stat().st_size)
                        self.assertEqual((layout.version, layout.os_version), (version, 0x1e0001a2))
                        image.seek(-64, 2)
                        magic, _, _, size, vbmeta, _ = struct.unpack('>4sIIQQQ', image.read(36))
                        self.assertEqual(magic, b'AVBf')
                        image.seek(vbmeta)
                        self.assertEqual(image.read(4), b'AVB0')
                        self.assertGreaterEqual(vbmeta, size)
                    self.assertEqual(reseal.split(output), (layout, b'shim', b'DTB', b'ramdisk'))
                    subprocess.run([sys.executable, '-I', reseal.AVBTOOL, 'verify_image', '--image', str(output)],
                                   check=True, capture_output=True)


if __name__ == '__main__':
    unittest.main()
