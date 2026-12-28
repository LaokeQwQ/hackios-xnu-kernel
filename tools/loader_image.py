"""Android boot layout shared by K90 image creation, resealing and LK preflight."""
import struct
from typing import NamedTuple


MARKER = 'hackios.loader=xnuloader'
VERSIONS = (1, 3, 4)
DEFAULT_OS = 0x1e0001a2  # Android 15.0.0, 2026-02


class Layout(NamedTuple):
    version: int
    os_version: int
    page: int
    kernel_size: int
    ramdisk_offset: int
    ramdisk_size: int


def header_args(version, os_version=DEFAULT_OS):
    major, minor, patch = os_version >> 25, (os_version >> 18) & 127, (os_version >> 11) & 127
    args = ['--header_version', str(version), '--os_version', f'{major}.{minor}.{patch}']
    if os_version & 0x7ff:
        year, month = 2000 + ((os_version >> 4) & 127), os_version & 15
        if not 1 <= month <= 12:
            raise ValueError('invalid Android OS patch level')
        args.extend(['--os_patch_level', f'{year}-{month:02d}'])
    if version in (3, 4):
        args.extend(['--cmdline', MARKER])
    return args


def parse_header(head, capacity, *, reference=False):
    """References may predate the marker. The resealer also checks the decoded XNUP."""
    if len(head) < 48 or head[:8] != b'ANDROID!':
        raise ValueError('expected an Android boot image')
    kernel, = struct.unpack_from('<I', head, 8)
    version, = struct.unpack_from('<I', head, 40)
    signature = 0
    if version == 1:
        ramdisk, = struct.unpack_from('<I', head, 16)
        page, _, os_version = struct.unpack_from('<III', head, 36)
        if page not in (2048, 4096):
            raise ValueError('invalid v1 page size')
    elif version in (3, 4):
        ramdisk, os_version, header_size = struct.unpack_from('<III', head, 12)
        if header_size != (1580 if version == 3 else 1584) or any(head[24:40]) or len(head) < header_size:
            raise ValueError('invalid modern Android boot header')
        if not reference and not head.startswith(MARKER.encode() + b'\0', 44):
            raise ValueError('missing xnuloader marker')
        page = 4096
        if version == 4:
            signature, = struct.unpack_from('<I', head, 1580)
    else:
        raise ValueError(f'unsupported Android boot header version {version}')
    if not reference and not os_version:
        raise ValueError('expected a nonzero os_version')
    if kernel < 3 or page + kernel > capacity or page + 3 > len(head):
        raise ValueError('kernel bounds are invalid')
    if head[page:page + 2] != b'\x1f\x8b' or (version != 1 and head[page + 2] != 8):
        raise ValueError('compressed loader prefix is missing')
    offset = page + (kernel + page - 1) // page * page
    if ramdisk and offset + ramdisk > capacity:
        raise ValueError('ramdisk bounds are invalid')
    if signature and offset + (ramdisk + page - 1) // page * page + signature > capacity:
        raise ValueError('boot signature bounds are invalid')
    return Layout(version, os_version, page, kernel, offset, ramdisk)
