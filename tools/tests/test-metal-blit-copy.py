#!/usr/bin/env python3
"""Host ASan+UBSan contract tests for AnnibaleMetalBlitEncoder buffer-to-texture copy."""

from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / "tools/userland-driver"


def extract_fn(text: str, marker: str) -> str:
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


HARNESS = r'''
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

struct rwa_device { int id; };
struct rwa_buffer { int id; };
struct rwa_texture { int id; };

enum RWCopyKind {
    RW_COPY_NONE, RW_COPY_BUFFER, RW_COPY_TEXTURE, RW_BLIT_TEXTURE,
    RW_COPY_MIPMAP, RW_COPY_BUFFER_TEXTURE, RW_COPY_ERROR,
    RW_COPY_CLEAR, RW_COPY_RGB2P_BEGIN, RW_COPY_RGB2P_END, RW_COPY_FILL,
    RW_COPY_SIGNAL_EVENT, RW_COPY_WAIT_EVENT,
    RW_COPY_ROTATION_LOAD, RW_COPY_ROTATION_STORE
};

static BOOL rw_sync_draws(void) { return NO; }

@interface FakeDevice : NSObject {
@public
    struct rwa_device _dev;
}
- (struct rwa_device *)mesaDevice;
@end
@implementation FakeDevice
- (struct rwa_device *)mesaDevice { return &_dev; }
@end

@interface AnnibaleMetalBuffer : NSObject {
@public
    FakeDevice *_dev;
    struct rwa_buffer *_mesa;
    void *_bytes;
    NSUInteger _len;
}
- (id)device;
- (struct rwa_buffer *)mesaBuffer;
- (void *)contents;
- (NSUInteger)length;
@end
@implementation AnnibaleMetalBuffer
- (id)device { return _dev; }
- (struct rwa_buffer *)mesaBuffer { return _mesa; }
- (void *)contents { return _bytes; }
- (NSUInteger)length { return _len; }
@end

@interface AnnibaleMetalTexture : NSObject {
@public
    FakeDevice *_dev;
    struct rwa_texture *_tex;
    struct rwa_texture *_rot;
}
- (id)device;
- (struct rwa_texture *)mesaTexture;
- (struct rwa_texture *)mesaShaderTexture;
- (struct rwa_texture *)annibaleRotationStorage;
@end
@implementation AnnibaleMetalTexture
- (id)device { return _dev; }
- (struct rwa_texture *)mesaTexture { return _tex; }
- (struct rwa_texture *)mesaShaderTexture { return _tex; }
- (struct rwa_texture *)annibaleRotationStorage { return _rot; }
@end

@interface AnnibaleMetalWork : NSObject {
@public
    enum RWCopyKind copyKind;
    size_t copyOffsets[2], copyLength;
    unsigned copyLevels[2], copySlices[2], copyOrigins[2][3], copySize[3];
    char copyError[128];
    id buffers[4];
    id textures[4];
    unsigned count, textureCount;
}
@end
@implementation AnnibaleMetalWork
@end

@interface FakeCommandBuffer : NSObject {
@public
    FakeDevice *_dev;
    AnnibaleMetalWork *_last;
}
- (id)device;
- (void)recordWork:(AnnibaleMetalWork *)w;
@end
@implementation FakeCommandBuffer
- (id)device { return _dev; }
- (void)recordWork:(AnnibaleMetalWork *)w {
    [_last release];
    _last = [w retain];
}
- (void)dealloc {
    [_last release];
    [super dealloc];
}
@end

static struct {
    int (*render_clear)(struct rwa_device *, const void *, char *, size_t);
    int (*texture_rotate)(struct rwa_texture *, struct rwa_texture *, bool, char *, size_t);
    int (*texture_rgb2p_pass)(struct rwa_texture *, bool, char *, size_t);
    int (*buffer_fill_nowait)(struct rwa_buffer *, size_t, size_t, uint8_t, char *, size_t);
    int (*buffer_fill)(struct rwa_buffer *, size_t, size_t, uint8_t, char *, size_t);
    int (*buffer_copy_nowait)(struct rwa_buffer *, size_t, struct rwa_buffer *, size_t, size_t, char *, size_t);
    int (*buffer_copy)(struct rwa_buffer *, size_t, struct rwa_buffer *, size_t, size_t, char *, size_t);
    int (*buffer_copy_to_texture)(struct rwa_buffer *, size_t, size_t, size_t,
                                  struct rwa_texture *, unsigned, unsigned,
                                  const unsigned[3], const unsigned[3], char *, size_t);
    int (*texture_generate_mipmaps)(struct rwa_texture *, char *, size_t);
    int (*texture_write)(struct rwa_texture *, unsigned, unsigned, const unsigned[3],
                         const unsigned[3], const void *, size_t, char *, size_t);
    int (*texture_copy_nowait)(struct rwa_texture *, unsigned, unsigned, const unsigned[3],
                               struct rwa_texture *, unsigned, unsigned, const unsigned[3],
                               const unsigned[3], char *, size_t);
    int (*texture_copy)(struct rwa_texture *, unsigned, unsigned, const unsigned[3],
                        struct rwa_texture *, unsigned, unsigned, const unsigned[3],
                        const unsigned[3], char *, size_t);
    int (*finish)(struct rwa_device *, char *, size_t);
} mesa;

/* Minimal rwa_draw stub so RW_COPY_CLEAR compiles cleanly in rw_run_copy. */
struct rwa_draw {
    struct rwa_texture *const *color;
    unsigned color_count;
    const float (*clear_color)[4];
    bool clears;
    struct rwa_texture *depth;
    float clear_depth;
    unsigned clear_stencil;
    bool clears_depth, clears_stencil;
};

static unsigned g_b2t_calls, g_tw_calls, g_finish_calls;
static size_t g_b2t_off, g_b2t_bpr, g_b2t_bpi;
static unsigned g_b2t_size[3], g_b2t_origin[3];
static const void *g_tw_ptrs[8];
static unsigned g_tw_z[8], g_tw_depth[8];

static int fake_finish(struct rwa_device *d, char *why, size_t why_size) {
    (void)d; (void)why; (void)why_size;
    g_finish_calls++;
    return 0;
}

static int fake_b2t(struct rwa_buffer *src, size_t off, size_t bpr, size_t bpi,
                    struct rwa_texture *dst, unsigned level, unsigned slice,
                    const unsigned origin[3], const unsigned size[3],
                    char *why, size_t why_size) {
    (void)src; (void)dst; (void)level; (void)slice; (void)why; (void)why_size;
    g_b2t_calls++;
    g_b2t_off = off;
    g_b2t_bpr = bpr;
    g_b2t_bpi = bpi;
    memcpy(g_b2t_origin, origin, sizeof(g_b2t_origin));
    memcpy(g_b2t_size, size, sizeof(g_b2t_size));
    return 0;
}

static int fake_tw(struct rwa_texture *dst, unsigned level, unsigned slice,
                   const unsigned origin[3], const unsigned size[3],
                   const void *bytes, size_t stride, char *why, size_t why_size) {
    (void)dst; (void)level; (void)slice; (void)stride; (void)why; (void)why_size;
    assert(g_tw_calls < 8);
    g_tw_ptrs[g_tw_calls] = bytes;
    g_tw_z[g_tw_calls] = origin[2];
    g_tw_depth[g_tw_calls] = size[2];
    g_tw_calls++;
    return 0;
}

/* Note: rw_run_copy references work->color/clearColor/etc. only under RW_COPY_CLEAR; provide them. */
@interface AnnibaleMetalWork (ClearFields)
@end

static int rw_run_copy_clear_stub(struct rwa_device *d, const void *dr, char *w, size_t ws) {
    (void)d; (void)dr; (void)w; (void)ws; return 0;
}
'''

# We extract only the copyFromBuffer method and the RW_COPY_BUFFER_TEXTURE block via a
# clean test wrapper that compiles the exact production method and rw_run_copy body.
WRAPPER = r'''
@interface AnnibaleMetalBlitEncoder : NSObject {
@public
    FakeCommandBuffer *_commandBuffer;
    BOOL _ended;
}
- (id)device;
- (void)rejectCopy:(const char *)reason;
- (void)copyFromBuffer:(id)source sourceOffset:(NSUInteger)sourceOffset
     sourceBytesPerRow:(NSUInteger)bytesPerRow sourceBytesPerImage:(NSUInteger)bytesPerImage
            sourceSize:(MTLSize)size toTexture:(id)destination
      destinationSlice:(NSUInteger)slice destinationLevel:(NSUInteger)level
     destinationOrigin:(MTLOrigin)origin;
@end

@implementation AnnibaleMetalBlitEncoder
- (id)device { return [_commandBuffer device]; }
- (void)rejectCopy:(const char *)reason {
    AnnibaleMetalWork *work = [[AnnibaleMetalWork alloc] init];
    work->copyKind = RW_COPY_ERROR;
    snprintf(work->copyError, sizeof(work->copyError), "%s", reason);
    [_commandBuffer recordWork:work];
    [work release];
}
__COPY_FROM_BUFFER__
@end

static int
run_b2t_only(AnnibaleMetalWork *work, char *why, size_t why_size)
{
__B2T_BLOCK__
    return -1;
}

int main(void) {
    @autoreleasepool {
        FakeDevice *dev = [FakeDevice new];
        FakeCommandBuffer *cb = [FakeCommandBuffer new];
        cb->_dev = dev;
        AnnibaleMetalBlitEncoder *enc = [AnnibaleMetalBlitEncoder new];
        enc->_commandBuffer = cb;

        uint8_t backing[512];
        memset(backing, 0x5a, sizeof(backing));
        struct rwa_buffer rbuf = { 1 };
        struct rwa_texture rtex = { 2 };

        AnnibaleMetalBuffer *buf = [AnnibaleMetalBuffer new];
        buf->_dev = dev; buf->_mesa = &rbuf; buf->_bytes = backing; buf->_len = sizeof(backing);
        AnnibaleMetalTexture *tex = [AnnibaleMetalTexture new];
        tex->_dev = dev; tex->_tex = &rtex;

        /* 1. Encoder preserves sourceBytesPerImage in work->copyOffsets[1]. */
        [enc copyFromBuffer:buf sourceOffset:32 sourceBytesPerRow:16 sourceBytesPerImage:96
                 sourceSize:MTLSizeMake(4, 2, 3) toTexture:tex destinationSlice:0 destinationLevel:1
          destinationOrigin:MTLOriginMake(1, 2, 4)];
        assert(cb->_last != nil && cb->_last->copyKind == RW_COPY_BUFFER_TEXTURE);
        assert(cb->_last->copyOffsets[0] == 32 && cb->_last->copyOffsets[1] == 96);
        assert(cb->_last->copyLength == 16 && cb->_last->copySize[2] == 3);

        /* 2. Primary path calls mesa.buffer_copy_to_texture with exact sourceBytesPerImage. */
        char why[256] = { 0 };
        mesa.buffer_copy_to_texture = fake_b2t;
        mesa.texture_write = fake_tw;
        mesa.finish = fake_finish;
        assert(run_b2t_only(cb->_last, why, sizeof(why)) == 0);
        assert(g_b2t_calls == 1 && g_b2t_off == 32 && g_b2t_bpr == 16 && g_b2t_bpi == 96);
        assert(g_b2t_origin[0] == 1 && g_b2t_origin[1] == 2 && g_b2t_origin[2] == 4);
        assert(g_b2t_size[0] == 4 && g_b2t_size[1] == 2 && g_b2t_size[2] == 3);
        assert(g_tw_calls == 0);

        /* 3. Fallback path (older dylib without buffer_copy_to_texture) slices 3D uploads by sourceBytesPerImage. */
        mesa.buffer_copy_to_texture = NULL;
        assert(run_b2t_only(cb->_last, why, sizeof(why)) == 0);
        assert(g_finish_calls == 1 && g_tw_calls == 3);
        for (unsigned z = 0; z < 3; z++) {
            assert(g_tw_ptrs[z] == backing + 32 + z * 96);
            assert(g_tw_z[z] == 4 + z && g_tw_depth[z] == 1);
        }

        /* 4. Fallback path rejects out-of-bounds sourceOffset and slice stride overflow. */
        cb->_last->copyOffsets[0] = sizeof(backing) + 1;
        assert(run_b2t_only(cb->_last, why, sizeof(why)) != 0);
        cb->_last->copyOffsets[0] = 400;
        cb->_last->copyOffsets[1] = 128; /* 400 + 2*128 > 512 */
        assert(run_b2t_only(cb->_last, why, sizeof(why)) != 0);

        [buf release]; [tex release]; [enc release]; [cb release]; [dev release];
        puts("AnnibaleMetalBlitEncoder buffer-to-texture copy + bytesPerImage + fallback bounds: PASS");
        return 0;
    }
}
'''


def main() -> int:
    blit_text = (DRIVER / "annibalemetal_blit.inc").read_text()
    copy_method = extract_fn(blit_text, "- (void)copyFromBuffer:(id)source sourceOffset:(NSUInteger)sourceOffset\n     sourceBytesPerRow:")
    b2t_block = extract_fn(blit_text, "if (work->copyKind == RW_COPY_BUFFER_TEXTURE)")
    code = (
        HARNESS
        + WRAPPER.replace("__COPY_FROM_BUFFER__", copy_method).replace("__B2T_BLOCK__", b2t_block)
    )
    with tempfile.TemporaryDirectory(prefix="metal-blit-copy-") as tmp:
        src = Path(tmp) / "test.m"
        exe = Path(tmp) / "test"
        src.write_text(code)
        subprocess.run(
            [
                "xcrun", "-sdk", "macosx", "clang", "-fno-objc-arc", "-fblocks",
                "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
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
