#!/usr/bin/env python3
"""Re-seal a loader boot image around a new XNUP container.

usage: reseal-loader-img.py REFERENCE.img PAYLOAD.bin -o OUT.img [--header-version {1,3,4}]

The reference supplies BootShim, UEFI FD, the DTB after the gzip stream and the ramdisk.
The output keeps the header version unless --header-version selects another format.

The container is padded to 16 bytes: the legacy shim copies its size rounded up to 16. The gzip
stream is zlib's own wrapper at level 9, which is what reproduces the v8 stream exactly. v8's own
container (89,224 bytes) went in unpadded; the same steps without the padding give the v8 file
back except the 20-byte header id, which v8 carries stale and LK does not check. This tool writes
the id mkbootimg computes.

The output fills the 96 MiB boot partition and ends in its own AVB hash footer (AOSP avbtool,
prebuilt/avb/). fastboot writes only the bytes of an image, so a shorter image leaves the old
footer at the end of the partition, and ABL looks for a vbmeta where that footer says. An unlocked
phone boots past a vbmeta whose digest does not match; one the new image has overwritten makes ABL
mark the slot unbootable and boot the other slot (item 7 of section 4 of the top-level
docs/plan/device-boot-target-sop.md). The salt and the rollback index are the stock boot_a's,
fixed so that the same inputs give the same image.
"""
import argparse
import hashlib
import mmap
import os
import struct
import subprocess
import sys
import tempfile
import zlib

from loader_image import DEFAULT_OS, VERSIONS, header_args, parse_header

HERE = os.path.dirname(os.path.abspath(__file__))
# AOSP's mkbootimg, the same file as Mu-Silicium's Resources/Scripts/mkbootimg.py
MKBOOTIMG = os.path.join(HERE, '..', 'prebuilt', 'uefi', 'mkbootimg.py')
# AOSP external/avb android-16.0.0_r4, unmodified (MIT licence in the file)
AVBTOOL = os.path.join(HERE, '..', 'prebuilt', 'avb', 'avbtool.py')
BOOT_PARTITION_BYTES = 96 << 20
# 128 MiB XNUP window plus BootShim and the 3 MiB FD.
MAX_PAYLOAD_BYTES = 128 << 20
MAX_BLOB_BYTES = MAX_PAYLOAD_BYTES + (4 << 20)
STOCK_SALT = 'b99ee1d9b485c77b089fc8f237c0fa43dacd3feb6b509d312fe095d3a77ac988'
STOCK_ROLLBACK_INDEX = 1769904000


def validate_container(container):
    if len(container) < 32 or container[:4] != b'XNUP':
        raise ValueError('payload: not an XNUP container')
    if struct.unpack_from('<I', container, 4)[0] != len(container) - 8:
        raise ValueError('payload: declared length differs from file length')
    at = 8
    for _ in range(65536):
        if at + 24 > len(container):
            break
        header = bytes(container[at:at + 24])
        name, size, reserved = struct.unpack('<16sII', header)
        at += 24
        if name[0] == 0:
            if header != bytes(24) or at != len(container):
                raise ValueError('payload: invalid terminator')
            return
        if b'\0' not in name or reserved:
            raise ValueError('payload: invalid entry header')
        name = name.split(b'\0', 1)[0]
        if name == b'payload.lz4':
            # The loader consumes kernel/ramdisk entries directly; it does not unpack this entry.
            raise ValueError('payload: payload.lz4 is unsupported; pass the uncompressed standalone XNUP')
        end = at + size
        at += (size + 15) & ~15
        if at > len(container) or any(container[end:at]):
            raise ValueError('payload: truncated entry or nonzero padding')
    raise ValueError('payload: missing terminator')


def split(path):
    with open(path, 'rb') as image:
        capacity = os.fstat(image.fileno()).st_size
        if capacity > BOOT_PARTITION_BYTES:
            raise ValueError('reference exceeds boot partition size')
        layout = parse_header(image.read(8192), capacity, reference=True)
        image.seek(layout.page)
        stream = zlib.decompressobj(31)
        blob = stream.decompress(image.read(layout.kernel_size), MAX_BLOB_BYTES)
        if not stream.eof:
            raise ValueError('incomplete or oversized loader stream')
        at = blob.find(b'XNUP')
        if at < 0 or at + 8 > len(blob):
            raise ValueError('no XNUP container in the kernel blob')
        size, = struct.unpack_from('<I', blob, at + 4)
        if size + 8 > MAX_PAYLOAD_BYTES or at + 8 + size > len(blob):
            raise ValueError('invalid reference XNUP length')
        validate_container(memoryview(blob)[at:at + 8 + size])
        image.seek(layout.ramdisk_offset)
        return layout, blob[:at], stream.unused_data, image.read(layout.ramdisk_size)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('reference')
    ap.add_argument('payload')
    ap.add_argument('-o', '--output', required=True)
    ap.add_argument('--header-version', type=int, choices=VERSIONS, help='default: keep reference format')
    args = ap.parse_args()

    with tempfile.TemporaryDirectory(prefix='reseal-') as tmp, open(args.payload, 'rb') as payload:
        kernel, rd = os.path.join(tmp, 'kernel'), os.path.join(tmp, 'ramdisk')
        length = os.fstat(payload.fileno()).st_size
        if not 32 <= length <= MAX_PAYLOAD_BYTES:
            sys.exit('invalid XNUP size (32 bytes to 128 MiB)')
        try:
            with mmap.mmap(payload.fileno(), 0, access=mmap.ACCESS_READ) as container:
                validate_container(container)
            layout, prefix, dtb, ramdisk = split(args.reference)
            version = args.header_version or layout.version
            os_version = layout.os_version if layout.version in (3, 4) and version != 1 else DEFAULT_OS
            header = header_args(version, os_version or DEFAULT_OS)
        except (ValueError, zlib.error) as error:
            sys.exit(str(error))
        packer = zlib.compressobj(9, zlib.DEFLATED, 31, 8)
        with open(kernel, 'wb') as output:
            output.write(packer.compress(prefix))
            for chunk in iter(lambda: payload.read(1 << 20), b''):
                output.write(packer.compress(chunk))
            output.write(packer.compress(b'\0' * (-length % 16)))
            output.write(packer.flush())
            output.write(dtb)
        open(rd, 'wb').write(ramdisk)
        subprocess.check_call([sys.executable, MKBOOTIMG, '--kernel', kernel, '--ramdisk', rd,
                               *header, '-o', args.output])
    subprocess.check_call([sys.executable, '-I', AVBTOOL, 'add_hash_footer', '--image', args.output,
                           '--partition_size', str(BOOT_PARTITION_BYTES), '--partition_name', 'boot',
                           '--hash_algorithm', 'sha256', '--salt', STOCK_SALT, '--algorithm', 'NONE',
                           '--rollback_index', str(STOCK_ROLLBACK_INDEX), '--rollback_index_location', '0'])
    digest = hashlib.sha256()
    with open(args.output, 'rb') as image:
        for chunk in iter(lambda: image.read(1 << 20), b''):
            digest.update(chunk)
    print(f'{args.output}: {os.path.getsize(args.output)} bytes, sha256 {digest.hexdigest()}; '
          f'shim+FD {len(prefix)} bytes, container {length} bytes, DTB {len(dtb)} bytes')


if __name__ == '__main__':
    main()
