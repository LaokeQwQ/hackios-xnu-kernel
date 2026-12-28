#!/usr/bin/env python3
"""Host ASan+UBSan contract tests for Wave 2 Metal userland-driver fixes:
1. #55: -newBufferWithBytesNoCopy:length:options:deallocator: accepts up to 256 MiB
   (including 1440x3170 BGRA frames of 0x116c000 B) and rejects oversize/overflow/zero/NULL.
2. #39: -dispatchThreadgroups:threadsPerThreadgroup: treats any zero grid or threadgroup
   dimension (such as 0x0x1 of 8x16x1) as a clean no-op instead of recording failing work.
"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / "tools/userland-driver"


def extract(path: Path, marker: str) -> str:
    text = path.read_text()
    start = text.index(marker)
    opening = text.index("{", start)
    depth = 0
    for tok in re.finditer(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'|[{}]',
                           text[opening:], re.S):
        if tok.group() == "{":
            depth += 1
        elif tok.group() == "}":
            depth -= 1
            if depth == 0:
                return text[start:opening + tok.end()]
    raise RuntimeError(f"unmatched braces for {marker}")


PREFIX = r'''
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <objc/message.h>
#include <assert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef unsigned io_connect_t;
#define RW_YIELD_THREADS (65536ull)
#define RW_YIELD_MAX_PIECES 8u

static unsigned checks, failures;
static void check(const char *name, bool ok) {
    checks++;
    failures += !ok;
    printf("%s %s\n", ok ? "PASS" : "FAIL", name);
}
static unsigned print_count;
static void rw_print(const char *fmt, ...) { (void)fmt; print_count++; }
static BOOL rw_gpu_yield(void) { return NO; }
static struct { void *dispatch_split; } mesa;

static unsigned buffer_inits;
static NSUInteger last_buffer_length;
static const void *last_buffer_bytes;

@interface AnnibaleMetalBuffer : NSObject
- (instancetype)initWithDevice:(id)device gpu:(io_connect_t)gpu
                         bytes:(const void *)bytes length:(NSUInteger)length
                   deallocator:(void (^)(void *, NSUInteger))deallocator;
@end
@implementation AnnibaleMetalBuffer
- (instancetype)initWithDevice:(id)device gpu:(io_connect_t)gpu
                         bytes:(const void *)bytes length:(NSUInteger)length
                   deallocator:(void (^)(void *, NSUInteger))deallocator {
    (void)device; (void)gpu; (void)deallocator;
    self = [super init];
    if (self) {
        buffer_inits++;
        last_buffer_length = length;
        last_buffer_bytes = bytes;
    }
    return self;
}
@end

@interface AnnibaleMetalDevice : NSObject {
@public
    io_connect_t _gpu;
}
- (uint64_t)maxBufferLengthInternal;
- (id)newBufferWithBytesNoCopy:(void *)bytes length:(NSUInteger)length
                       options:(NSUInteger)options
                   deallocator:(void (^)(void *, NSUInteger))deallocator;
@end
@implementation AnnibaleMetalDevice
'''

MIDDLE = r'''
@end

@interface FakeComputePipeline : NSObject
- (BOOL)groupFree;
- (NSString *)annibaleKernelName;
@end
@implementation FakeComputePipeline
- (BOOL)groupFree { return YES; }
- (NSString *)annibaleKernelName { return @"fakeKernel"; }
@end

static unsigned recorded_dispatches;
static MTLSize last_groups, last_size;

@interface AnnibaleMetalComputeEncoder : NSObject {
@public
    BOOL _ended, _complained;
    id _pipeline;
    unsigned _imageblockSize[2];
    const unsigned *_split;
}
- (void)recordDispatchGroups:(MTLSize)groups threadsPerThreadgroup:(MTLSize)size
                 splitCounts:(const unsigned *)split;
- (void)dispatchThreadgroups:(MTLSize)groups threadsPerThreadgroup:(MTLSize)size;
@end
@implementation AnnibaleMetalComputeEncoder
- (void)recordDispatchGroups:(MTLSize)groups threadsPerThreadgroup:(MTLSize)size
                 splitCounts:(const unsigned *)split {
    (void)split;
    recorded_dispatches++;
    last_groups = groups;
    last_size = size;
}
'''

MAIN = r'''
@end

int main(void) {
    @autoreleasepool {
        AnnibaleMetalDevice *dev = [AnnibaleMetalDevice new];
        char dummy[16] = { 0 };

        /* #55: Douyin 1440x3170 (0x116c000 B) and 1440x3122 (0x1128000 B) no-copy buffers. */
        id b1 = [dev newBufferWithBytesNoCopy:dummy length:0x116c000 options:0 deallocator:nil];
        check("1440x3170 BGRA 0x116c000 accepted", b1 != nil && last_buffer_length == 0x116c000);
        [b1 release];

        id b2 = [dev newBufferWithBytesNoCopy:dummy length:0x1128000 options:0 deallocator:nil];
        check("1440x3122 BGRA 0x1128000 accepted", b2 != nil && last_buffer_length == 0x1128000);
        [b2 release];

        id b3 = [dev newBufferWithBytesNoCopy:dummy length:(256ULL << 20) options:0 deallocator:nil];
        check("exact 256 MiB accepted", b3 != nil && last_buffer_length == (256ULL << 20));
        [b3 release];

        id b4 = [dev newBufferWithBytesNoCopy:dummy length:((256ULL << 20) - 1) options:0 deallocator:nil];
        check("256 MiB - 1 page-rounds to 256 MiB and is accepted", b4 != nil);
        [b4 release];

        unsigned prev = buffer_inits;
        check("256 MiB + 1 refused", [dev newBufferWithBytesNoCopy:dummy length:((256ULL << 20) + 1) options:0 deallocator:nil] == nil);
        check("NSUIntegerMax overflow refused", [dev newBufferWithBytesNoCopy:dummy length:NSUIntegerMax options:0 deallocator:nil] == nil);
        check("zero length refused", [dev newBufferWithBytesNoCopy:dummy length:0 options:0 deallocator:nil] == nil);
        check("NULL bytes refused", [dev newBufferWithBytesNoCopy:NULL length:4096 options:0 deallocator:nil] == nil);
        check("refusals do not invoke AnnibaleMetalBuffer init", buffer_inits == prev);
        [dev release];

        /* #39: zero-threadgroup and zero-thread-size dispatches are silent no-ops. */
        AnnibaleMetalComputeEncoder *enc = [AnnibaleMetalComputeEncoder new];
        enc->_pipeline = [FakeComputePipeline new];
        unsigned prints_before = print_count;

        [enc dispatchThreadgroups:MTLSizeMake(0, 0, 1) threadsPerThreadgroup:MTLSizeMake(8, 16, 1)];
        [enc dispatchThreadgroups:MTLSizeMake(4, 0, 1) threadsPerThreadgroup:MTLSizeMake(8, 16, 1)];
        [enc dispatchThreadgroups:MTLSizeMake(0, 4, 1) threadsPerThreadgroup:MTLSizeMake(8, 16, 1)];
        [enc dispatchThreadgroups:MTLSizeMake(4, 4, 0) threadsPerThreadgroup:MTLSizeMake(8, 16, 1)];
        [enc dispatchThreadgroups:MTLSizeMake(2, 2, 1) threadsPerThreadgroup:MTLSizeMake(8, 0, 1)];
        check("zero-dimension dispatches record no work", recorded_dispatches == 0);
        check("zero-dimension dispatches emit no log spam", print_count == prints_before);

        [enc dispatchThreadgroups:MTLSizeMake(2, 3, 1) threadsPerThreadgroup:MTLSizeMake(8, 16, 1)];
        check("non-zero dispatch records exact grid",
              recorded_dispatches == 1 && last_groups.width == 2 && last_groups.height == 3 &&
              last_groups.depth == 1 && last_size.width == 8 && last_size.height == 16 &&
              last_size.depth == 1);

        [enc->_pipeline release];
        [enc release];
        printf("RESULT checks=%u failures=%u\n", checks, failures);
        return failures ? 1 : 0;
    }
}
'''


def main() -> int:
    caps = DRIVER / "annibalemetal_device_caps.inc"
    comp = DRIVER / "annibalemetal_compute_argencoder.inc"
    code = (
        PREFIX
        + extract(caps, "- (uint64_t)maxBufferLengthInternal")
        + "\n"
        + extract(caps, "- (id)newBufferWithBytesNoCopy:(void *)bytes")
        + MIDDLE
        + extract(comp, "- (void)dispatchThreadgroups:(MTLSize)groups threadsPerThreadgroup:(MTLSize)size")
        + MAIN
    )
    with tempfile.TemporaryDirectory(prefix="metal-wave2-contracts-") as tmp:
        src = Path(tmp) / "test.m"
        exe = Path(tmp) / "test"
        src.write_text(code)
        subprocess.run(
            [
                "xcrun", "-sdk", "macosx", "clang", "-fno-objc-arc", "-fblocks",
                "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                "-fsanitize=address,undefined",
                "-framework", "Foundation", "-framework", "Metal",
                str(src), "-o", str(exe),
            ],
            check=True,
        )
        res = subprocess.run([str(exe)], check=True, text=True, capture_output=True)
        print(res.stdout, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
