#!/usr/bin/env python3
"""Host ASan+UBSan unit test for Wave 5 Track I2 Metal driver contracts.

Extracts production methods directly from annibalemetal_work.inc, annibalemetal_blit.inc,
annibalemetal_renderencoder.inc, and annibalemetal_renderencoder_spi.inc and verifies:
  1. Multi-draw MTLLoadActionDontCare + framebuffer fetch ([[color(n)]]) pass-wide promotion
     onto _firstPassWork (both RW_COPY_NONE first draw and RW_COPY_CLEAR first work), while
     keeping unread DontCare attachments unpromoted (preserving Mesa 0039) and preserving
     explicit MTLLoadActionClear colors.
  2. Separate Depth32Float + Stencil8 aspect synchronization via RW_COPY_STENCIL_LOAD and
     RW_COPY_STENCIL_STORE across Load/Clear/DontCare, Store/DontCare/deferred Unknown,
     clear-only passes, empty passes, and rw_run_copy() dispatch / NULL-fallback / error paths.
  3. Late MSAA / yInvert / cross-format setColorResolveTexture:...yInvert:atIndex: propagation
     onto _lastDraw in endEncoding (zero mid-pass resolves on earlier draws), suppression by
     late setColorStoreAction:DontCare/Store or setColorResolveTexture:nil, and leak-free
     reference ownership under ASan+UBSan.
"""
from __future__ import annotations

import pathlib
import subprocess
import tempfile

KERNEL_DIR = pathlib.Path(__file__).resolve().parents[2]
DRV = KERNEL_DIR / "tools/userland-driver"


def extract_method(text: str, start_marker: str) -> str:
    start = text.index(start_marker)
    end = text.index("\n}\n", start) + 3
    return text[start:end]


def main() -> int:
    work_src = (DRV / "annibalemetal_work.inc").read_text()
    work_impl = work_src[: work_src.index("/* Apple's own")]
    blit_src = (DRV / "annibalemetal_blit.inc").read_text()
    stencil_copy_branch = blit_src[
        blit_src.index("\tif (work->copyKind == RW_COPY_STENCIL_LOAD"):
        blit_src.index("\tif (work->copyKind == RW_COPY_CLEAR")
    ]
    enc_src = (DRV / "annibalemetal_renderencoder.inc").read_text()
    spi_src = (DRV / "annibalemetal_renderencoder_spi.inc").read_text()

    rot = extract_method(enc_src, "- (void)recordRotatedColor:(id)texture load:(BOOL)load\n")
    imported = extract_method(enc_src, "- (void)recordImportedColorPass:(BOOL)begin\n")
    st_load = extract_method(enc_src, "- (void)recordSeparateStencilLoadIfNeeded\n")
    st_store = extract_method(enc_src, "- (void)recordSeparateStencilStoreIfNeeded\n")
    clear_m = extract_method(enc_src, "- (void)recordPassClearBeforeEnding:(BOOL)ending\n")
    droppable = extract_method(enc_src, "- (BOOL)storeMayBeDropped:(NSUInteger)i\n")
    store_actions = spi_src[
        spi_src.index("- (void)setColorStoreAction:(NSUInteger)action atIndex:"):
        spi_src.index("- (void)setColorStoreActionOptions:")
    ]
    spi_helper = extract_method(spi_src, "static id\nrw_resolve_view(")
    spi_resolve = spi_src[
        spi_src.index("- (void)setColorResolveTexture:(id)texture\n"):
        spi_src.index("/*\n * Served by construction")
    ].rstrip()
    end_enc = extract_method(spi_src, "- (void)endEncoding\n")

    source = f"""
#import <Foundation/Foundation.h>
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define RW_ONCE(...) do {{ }} while (0)
#define RW_MAX_BUFFERS 32
#define RW_UNSTORED_COLOR(i) (1u << (16 + (i)))
#define RW_UNSTORED_DEPTH_STENCIL (1u << 24)

static bool rw_log_verbose = false;
static bool rw_one_sample(void) {{ return false; }}
static void rw_print(const char *fmt, ...) {{ (void)fmt; }}

enum RWCopyKind {{
    RW_COPY_NONE, RW_COPY_BUFFER, RW_COPY_TEXTURE, RW_BLIT_TEXTURE,
    RW_COPY_MIPMAP, RW_COPY_BUFFER_TEXTURE, RW_COPY_ERROR,
    RW_COPY_CLEAR, RW_COPY_RGB2P_BEGIN, RW_COPY_RGB2P_END, RW_COPY_FILL,
    RW_COPY_SIGNAL_EVENT, RW_COPY_WAIT_EVENT,
    RW_COPY_ROTATION_LOAD, RW_COPY_ROTATION_STORE,
    RW_COPY_STENCIL_LOAD, RW_COPY_STENCIL_STORE,
}};

enum {{
    MTLLoadActionDontCare = 0,
    MTLLoadActionLoad = 1,
    MTLLoadActionClear = 2,
}};

enum {{
    MTLStoreActionDontCare = 0,
    MTLStoreActionStore = 1,
    MTLStoreActionMultisampleResolve = 2,
    MTLStoreActionStoreAndMultisampleResolve = 3,
    MTLStoreActionUnknown = 4,
}};

enum {{ MTLTextureType3D = 7 }};

struct rwa_texture {{ unsigned id; }};
static unsigned g_stencil_copy_calls = 0;
static struct rwa_texture *g_stencil_src[8];
static struct rwa_texture *g_stencil_dst[8];

static int
mock_texture_copy_stencil(struct rwa_texture *src, struct rwa_texture *dst,
                          char *why, size_t why_size)
{{
    (void)why; (void)why_size;
    assert(g_stencil_copy_calls < 8);
    g_stencil_src[g_stencil_copy_calls] = src;
    g_stencil_dst[g_stencil_copy_calls] = dst;
    g_stencil_copy_calls++;
    return 0;
}}

static struct {{
    int (*texture_copy_stencil)(struct rwa_texture *, struct rwa_texture *, char *, size_t);
}} mesa = {{ .texture_copy_stencil = mock_texture_copy_stencil }};

static unsigned g_tex_destroyed = 0;

@protocol MTLTexture
- (NSUInteger)sampleCount;
- (NSUInteger)pixelFormat;
- (NSUInteger)textureType;
- (id)newTextureViewWithPixelFormat:(NSUInteger)format textureType:(NSUInteger)type
                             levels:(NSRange)levels slices:(NSRange)slices;
@end

@interface AnnibaleMetalTexture : NSObject<MTLTexture> {{
@public
    struct rwa_texture *_tex;
    NSUInteger _samples;
    NSUInteger _format;
    BOOL _surface;
}}
- (struct rwa_texture *)mesaTexture;
- (void *)annibaleRotationStorage;
@end

@implementation AnnibaleMetalTexture
- (NSUInteger)sampleCount {{ return _samples ? _samples : 1; }}
- (NSUInteger)pixelFormat {{ return _format ? _format : 80; }}
- (NSUInteger)textureType {{ return 2; }}
- (id)newTextureViewWithPixelFormat:(NSUInteger)format textureType:(NSUInteger)type
                             levels:(NSRange)levels slices:(NSRange)slices {{
    (void)format; (void)type; (void)levels; (void)slices;
    return nil;
}}
- (struct rwa_texture *)mesaTexture {{ return _tex; }}
- (void *)annibaleRotationStorage {{ return NULL; }}
- (void)dealloc {{ g_tex_destroyed++; [super dealloc]; }}
@end

static BOOL rw_same_texture(id a, id b) {{ return a != nil && a == b; }}
static BOOL rw_texture_has_iosurface(id t) {{ return t != nil && ((AnnibaleMetalTexture *)t)->_surface; }}

@interface AnnibaleMetalComputePipeline : NSObject
@end
@implementation AnnibaleMetalComputePipeline
@end

@interface AnnibaleMetalRenderPipeline : NSObject {{
@public
    unsigned _fbfetchTargets;
}}
- (unsigned)fbfetchTargets;
@end
@implementation AnnibaleMetalRenderPipeline
- (unsigned)fbfetchTargets {{ return _fbfetchTargets; }}
@end

@interface AnnibaleMetalWork : NSObject {{
@private
    BOOL _ownsResources;
@public
    enum RWCopyKind copyKind;
    AnnibaleMetalComputePipeline *pipeline;
    AnnibaleMetalRenderPipeline *render;
    id color[8];
    unsigned colorCount;
    id resolve[8];
    float clearColor[8][4];
    BOOL clears;
    unsigned discards;
    id depth;
    id stencil;
    id depthStencilState;
    float clearDepth;
    unsigned clearStencil;
    BOOL clearsDepth, clearsStencil;
    unsigned resolveYInvertMask;
    id indexBuffer;
    id sharedEvent;
    id vertexBuffers[RW_MAX_BUFFERS];
    unsigned vertexBufferCount;
    id buffers[RW_MAX_BUFFERS];
    id textures[RW_MAX_BUFFERS];
    id samplers[RW_MAX_BUFFERS];
    unsigned count, textureCount, samplerCount;
    id vertexTextures[RW_MAX_BUFFERS];
    id vertexSamplers[RW_MAX_BUFFERS];
    unsigned vertexTextureCount, vertexSamplerCount;
}}
- (void)retainResources;
- (void)setResolveTexture:(id)texture atIndex:(unsigned)index;
@end

{work_impl}

static int
run_stencil_copy(AnnibaleMetalWork *work, char *why, size_t why_size)
{{
{stencil_copy_branch}
    snprintf(why, why_size, "unexpected copyKind");
    return -1;
}}

@interface AnnibaleMetalCommandBuffer : NSObject {{
@public
    NSMutableArray *jobs;
}}
- (void)recordWork:(AnnibaleMetalWork *)w;
@end

@implementation AnnibaleMetalCommandBuffer
- (instancetype)init {{
    self = [super init];
    jobs = [[NSMutableArray alloc] init];
    return self;
}}
- (void)recordWork:(AnnibaleMetalWork *)w {{
    [w retainResources];
    [jobs addObject:w];
}}
- (void)dealloc {{ [jobs release]; [super dealloc]; }}
@end

static void
rw_record_resolve_blits(AnnibaleMetalCommandBuffer *cb, unsigned n, id *color, id *resolveTo,
                        const unsigned *cl, const unsigned *cs, const unsigned *rl, const unsigned *rs)
{{
    (void)cb; (void)n; (void)color; (void)resolveTo; (void)cl; (void)cs; (void)rl; (void)rs;
}}

@interface BaseEnc : NSObject
- (void)endEncoding;
@end
@implementation BaseEnc
- (void)endEncoding {{}}
@end

@interface TestEnc : BaseEnc {{
@public
    AnnibaleMetalCommandBuffer *_commandBuffer;
    AnnibaleMetalRenderPipeline *_pipeline;
    id _attachment[8];
    id _color[8];
    unsigned _colorCount;
    uint8_t _loadAction[8];
    id _resolve[8];
    id _resolveTo[8];
    unsigned _resolveLevel[8], _resolveSlice[8];
    unsigned _colorLevel[8], _colorSlice[8];
    float _clearColor[8][4];
    BOOL _clears;
    unsigned _discards;
    unsigned _dontCareInitialMask;
    unsigned _passFbfetchMask;
    unsigned _colorStoreSuppressedResolveMask;
    unsigned _storeDiscards;
    AnnibaleMetalWork *_firstPassWork;
    AnnibaleMetalWork *_lastDraw;
    id _depth;
    id _stencil;
    uint8_t _stencilLoadAction;
    uint8_t _stencilStoreAction;
    BOOL _separateStencil, _separateStencilLoaded, _stencilPassTouched;
    id _depthStencilState;
    float _clearDepth;
    unsigned _clearStencil;
    BOOL _clearsDepth, _clearsStencil;
    unsigned _resolveYInvertMask;
    unsigned _directResolveMask;
    BOOL _ended, _importedColorPassBegun;
}}
- (BOOL)storeMayBeDropped:(NSUInteger)i;
- (void)setColorResolveTexture:(id)texture slice:(NSUInteger)slice
                     depthPlane:(NSUInteger)depthPlane level:(NSUInteger)level
                       yInvert:(BOOL)yInvert atIndex:(NSUInteger)index;
- (void)setColorStoreAction:(NSUInteger)action atIndex:(NSUInteger)index;
- (void)setStencilStoreAction:(NSUInteger)action;
- (void)recordSyntheticDraw:(AnnibaleMetalRenderPipeline *)pipe;
@end

{spi_helper}

@implementation TestEnc
{rot}
{imported}
{st_load}
{st_store}
{clear_m}
{droppable}
{store_actions}
{spi_resolve}
{end_enc}

- (void)recordSyntheticDraw:(AnnibaleMetalRenderPipeline *)pipe
{{
    _pipeline = pipe;
    [self recordSeparateStencilLoadIfNeeded];
    [self recordPassClearBeforeEnding:NO];
    [self recordImportedColorPass:YES];
    _stencilPassTouched = YES;
    _passFbfetchMask |= [_pipeline fbfetchTargets];
    AnnibaleMetalWork *work = [[AnnibaleMetalWork alloc] init];
    work->copyKind = RW_COPY_NONE;
    work->render = _pipeline;
    work->discards = _discards;
    _discards = 0;
    work->colorCount = _colorCount;
    for (unsigned i = 0; i < _colorCount; i++) work->color[i] = _color[i];
    work->depth = _depth;
    work->stencil = _stencil;
    [_commandBuffer recordWork:work];
    if (_firstPassWork == nil) _firstPassWork = [work retain];
    [_lastDraw release];
    _lastDraw = work;
}}

- (void)dealloc
{{
    for (unsigned i = 0; i < 8; i++) {{
        [_attachment[i] release];
        [_color[i] release];
        [_resolve[i] release];
        [_resolveTo[i] release];
    }}
    [_depth release];
    [_stencil release];
    [_firstPassWork release];
    [_lastDraw release];
    [super dealloc];
}}
@end

static void
test_fbfetch_dontcare_promotion(void)
{{
    /* 1a. Multi-draw pass: color0=DontCare, color1=DontCare, no initial clears.
     * Draw 0 is plain; Draw 1 reads [[color(0)]] via fbfetch; color1 is unread. */
    AnnibaleMetalCommandBuffer *cb = [AnnibaleMetalCommandBuffer new];
    TestEnc *e = [TestEnc new];
    e->_commandBuffer = cb;
    AnnibaleMetalTexture *c0 = [AnnibaleMetalTexture new];
    AnnibaleMetalTexture *c1 = [AnnibaleMetalTexture new];
    AnnibaleMetalRenderPipeline *plain = [AnnibaleMetalRenderPipeline new];
    AnnibaleMetalRenderPipeline *fetch0 = [AnnibaleMetalRenderPipeline new];
    fetch0->_fbfetchTargets = 1u << 0;
    e->_colorCount = 2;
    e->_attachment[0] = [c0 retain]; e->_color[0] = [c0 retain];
    e->_attachment[1] = [c1 retain]; e->_color[1] = [c1 retain];
    e->_loadAction[0] = MTLLoadActionDontCare;
    e->_loadAction[1] = MTLLoadActionDontCare;
    e->_discards = (1u << 0) | (1u << 1);
    e->_dontCareInitialMask = (1u << 0) | (1u << 1);

    [e recordSyntheticDraw:plain];
    [e recordSyntheticDraw:fetch0];
    [e endEncoding];

    assert([cb->jobs count] == 2);
    AnnibaleMetalWork *d0 = cb->jobs[0];
    AnnibaleMetalWork *d1 = cb->jobs[1];
    /* Draw 0 promoted ONLY color0 to zero-clear; color1 remains DontCare (preserves 0039). */
    assert(d0->clears == YES);
    assert(d0->clearColor[0][0] == 0.0f && d0->clearColor[0][3] == 0.0f);
    assert((d0->discards & (1u << 0)) == 0);
    assert((d0->discards & (1u << 8)) != 0);
    assert((d0->discards & (1u << 1)) != 0);
    assert((d0->discards & (1u << 9)) == 0);
    assert(d1->clears == NO && (d1->discards & 0xffffu) == 0);
    [e release]; [cb release]; [plain release]; [fetch0 release]; [c0 release]; [c1 release];

    /* 1b. Pass with initial depth clear (so _firstPassWork is RW_COPY_CLEAR):
     * color0=DontCare promoted on RW_COPY_CLEAR, color1=Clear(red) preserved! */
    cb = [AnnibaleMetalCommandBuffer new];
    e = [TestEnc new];
    e->_commandBuffer = cb;
    c0 = [AnnibaleMetalTexture new];
    c1 = [AnnibaleMetalTexture new];
    plain = [AnnibaleMetalRenderPipeline new];
    fetch0 = [AnnibaleMetalRenderPipeline new];
    fetch0->_fbfetchTargets = (1u << 0) | (1u << 1);
    e->_colorCount = 2;
    e->_attachment[0] = [c0 retain]; e->_color[0] = [c0 retain];
    e->_attachment[1] = [c1 retain]; e->_color[1] = [c1 retain];
    e->_clears = YES;
    e->_clearColor[1][0] = 1.0f; e->_clearColor[1][3] = 1.0f;
    e->_discards = (1u << 0) | (1u << 9);
    e->_dontCareInitialMask = (1u << 0);
    e->_clearsDepth = YES; e->_clearDepth = 1.0f;

    [e recordSyntheticDraw:plain];
    [e recordSyntheticDraw:fetch0];
    [e endEncoding];

    assert([cb->jobs count] == 3);
    AnnibaleMetalWork *clr = cb->jobs[0];
    assert(clr->copyKind == RW_COPY_CLEAR && clr->clears == YES);
    assert((clr->discards & (1u << 0)) == 0 && (clr->discards & (1u << 8)) != 0);
    assert((clr->discards & (1u << 9)) != 0);
    assert(clr->clearColor[0][0] == 0.0f && clr->clearColor[1][0] == 1.0f);
    [e release]; [cb release]; [plain release]; [fetch0 release]; [c0 release]; [c1 release];

    /* 1c. CoreAnimation unread DontCare pass (no fbfetch pipeline): zero clears promoted. */
    cb = [AnnibaleMetalCommandBuffer new];
    e = [TestEnc new];
    e->_commandBuffer = cb;
    c0 = [AnnibaleMetalTexture new];
    plain = [AnnibaleMetalRenderPipeline new];
    e->_colorCount = 1;
    e->_attachment[0] = [c0 retain]; e->_color[0] = [c0 retain];
    e->_discards = 1u << 0;
    e->_dontCareInitialMask = 1u << 0;
    [e recordSyntheticDraw:plain];
    [e endEncoding];
    assert([cb->jobs count] == 1);
    d0 = cb->jobs[0];
    assert(d0->clears == NO && (d0->discards & (1u << 0)) != 0 && (d0->discards & (1u << 8)) == 0);
    [e release]; [cb release]; [plain release]; [c0 release];
}}

static void
test_separate_depth_stencil_sync(void)
{{
    struct rwa_texture r_depth = {{ .id = 10 }}, r_stencil = {{ .id = 20 }};
    char why[128] = {{ 0 }};

    /* 2a. Load + Store + 1 draw -> STENCIL_LOAD (stencil->depth), DRAW, STENCIL_STORE (depth->stencil) */
    AnnibaleMetalCommandBuffer *cb = [AnnibaleMetalCommandBuffer new];
    TestEnc *e = [TestEnc new];
    e->_commandBuffer = cb;
    AnnibaleMetalTexture *z = [AnnibaleMetalTexture new]; z->_tex = &r_depth;
    AnnibaleMetalTexture *s = [AnnibaleMetalTexture new]; s->_tex = &r_stencil;
    AnnibaleMetalRenderPipeline *pipe = [AnnibaleMetalRenderPipeline new];
    e->_depth = [z retain]; e->_stencil = [s retain];
    e->_separateStencil = YES;
    e->_stencilLoadAction = MTLLoadActionLoad;
    e->_stencilStoreAction = MTLStoreActionStore;
    [e recordSyntheticDraw:pipe];
    [e endEncoding];
    assert([cb->jobs count] == 3);
    AnnibaleMetalWork *w0 = cb->jobs[0], *w1 = cb->jobs[1], *w2 = cb->jobs[2];
    assert(w0->copyKind == RW_COPY_STENCIL_LOAD && w0->textures[0] == s && w0->textures[1] == z);
    assert(w1->copyKind == RW_COPY_NONE);
    assert(w2->copyKind == RW_COPY_STENCIL_STORE && w2->textures[0] == z && w2->textures[1] == s);

    g_stencil_copy_calls = 0;
    assert(run_stencil_copy(w0, why, sizeof(why)) == 0);
    assert(run_stencil_copy(w2, why, sizeof(why)) == 0);
    assert(g_stencil_copy_calls == 2);
    assert(g_stencil_src[0] == &r_stencil && g_stencil_dst[0] == &r_depth);
    assert(g_stencil_src[1] == &r_depth && g_stencil_dst[1] == &r_stencil);

    /* Older AIR library without rwa_texture_copy_stencil degrades cleanly. */
    mesa.texture_copy_stencil = NULL;
    assert(run_stencil_copy(w0, why, sizeof(why)) == 0);
    mesa.texture_copy_stencil = mock_texture_copy_stencil;

    /* Missing AIR backing fails loudly. */
    s->_tex = NULL;
    assert(run_stencil_copy(w0, why, sizeof(why)) == -1);
    s->_tex = &r_stencil;
    [e release]; [cb release];

    /* 2b. Clear + Store + 0 draws (clear-only stencil pass) -> RW_COPY_CLEAR, RW_COPY_STENCIL_STORE */
    cb = [AnnibaleMetalCommandBuffer new];
    e = [TestEnc new];
    e->_commandBuffer = cb;
    e->_depth = [z retain]; e->_stencil = [s retain];
    e->_separateStencil = YES;
    e->_stencilLoadAction = MTLLoadActionClear;
    e->_stencilStoreAction = MTLStoreActionStore;
    e->_clearsStencil = YES; e->_clearStencil = 0x5Au;
    [e endEncoding];
    assert([cb->jobs count] == 2);
    assert(((AnnibaleMetalWork *)cb->jobs[0])->copyKind == RW_COPY_CLEAR);
    assert(((AnnibaleMetalWork *)cb->jobs[1])->copyKind == RW_COPY_STENCIL_STORE);
    [e release]; [cb release];

    /* 2c. Load + Unknown -> late setStencilStoreAction:DontCare drops store! */
    cb = [AnnibaleMetalCommandBuffer new];
    e = [TestEnc new];
    e->_commandBuffer = cb;
    e->_depth = [z retain]; e->_stencil = [s retain];
    e->_separateStencil = YES;
    e->_stencilLoadAction = MTLLoadActionLoad;
    e->_stencilStoreAction = MTLStoreActionUnknown;
    [e recordSyntheticDraw:pipe];
    [e setStencilStoreAction:MTLStoreActionDontCare];
    [e endEncoding];
    assert([cb->jobs count] == 2);
    assert(((AnnibaleMetalWork *)cb->jobs[0])->copyKind == RW_COPY_STENCIL_LOAD);
    assert(((AnnibaleMetalWork *)cb->jobs[1])->copyKind == RW_COPY_NONE);
    [e release]; [cb release];

    /* 2d. Empty pass (Load + Store, 0 draws, 0 clears) emits 0 jobs. */
    cb = [AnnibaleMetalCommandBuffer new];
    e = [TestEnc new];
    e->_commandBuffer = cb;
    e->_depth = [z retain]; e->_stencil = [s retain];
    e->_separateStencil = YES;
    e->_stencilLoadAction = MTLLoadActionLoad;
    e->_stencilStoreAction = MTLStoreActionStore;
    [e endEncoding];
    assert([cb->jobs count] == 0);
    [e release]; [cb release]; [pipe release]; [z release]; [s release];
}}

static void
test_late_msaa_resolve_propagation(void)
{{
    unsigned d0_destroyed = g_tex_destroyed;
    AnnibaleMetalCommandBuffer *cb = [AnnibaleMetalCommandBuffer new];
    TestEnc *e = [TestEnc new];
    e->_commandBuffer = cb;
    AnnibaleMetalTexture *msaa = [AnnibaleMetalTexture new];
    msaa->_samples = 4; msaa->_format = 70; /* RGBA8Unorm */
    AnnibaleMetalTexture *drawable = [AnnibaleMetalTexture new];
    drawable->_samples = 1; drawable->_format = 80; /* BGRA8Unorm */
    AnnibaleMetalRenderPipeline *pipe = [AnnibaleMetalRenderPipeline new];

    e->_colorCount = 1;
    e->_attachment[0] = [msaa retain];
    e->_color[0] = [msaa retain];
    [e recordSyntheticDraw:pipe];
    [e recordSyntheticDraw:pipe];
    /* Late GLES resolve bound AFTER draws! */
    [e setColorResolveTexture:drawable slice:0 depthPlane:0 level:0 yInvert:YES atIndex:0];
    [e setColorStoreAction:MTLStoreActionMultisampleResolve atIndex:0];
    [e endEncoding];

    assert([cb->jobs count] == 2);
    AnnibaleMetalWork *first = cb->jobs[0];
    AnnibaleMetalWork *last = cb->jobs[1];
    assert(first->resolve[0] == nil && first->resolveYInvertMask == 0);
    assert(last->resolve[0] == drawable && last->resolveYInvertMask == 1u);
    [e release]; [cb release]; [pipe release]; [msaa release]; [drawable release];
    assert(g_tex_destroyed - d0_destroyed == 2);

    /* Suppression: late setColorStoreAction:Store suppresses resolve on _lastDraw. */
    d0_destroyed = g_tex_destroyed;
    cb = [AnnibaleMetalCommandBuffer new];
    e = [TestEnc new];
    e->_commandBuffer = cb;
    msaa = [AnnibaleMetalTexture new]; msaa->_samples = 4; msaa->_format = 70;
    drawable = [AnnibaleMetalTexture new]; drawable->_samples = 1; drawable->_format = 80;
    pipe = [AnnibaleMetalRenderPipeline new];
    e->_colorCount = 1;
    e->_attachment[0] = [msaa retain];
    e->_color[0] = [msaa retain];
    [e recordSyntheticDraw:pipe];
    [e setColorResolveTexture:drawable slice:0 depthPlane:0 level:0 yInvert:YES atIndex:0];
    [e setColorStoreAction:MTLStoreActionStore atIndex:0];
    [e endEncoding];
    last = cb->jobs[0];
    assert(last->resolve[0] == nil && last->resolveYInvertMask == 0);
    [e release]; [cb release]; [pipe release]; [msaa release]; [drawable release];
    assert(g_tex_destroyed - d0_destroyed == 2);
}}

int
main(void)
{{
    @autoreleasepool {{
        test_fbfetch_dontcare_promotion();
        test_separate_depth_stencil_sync();
        test_late_msaa_resolve_propagation();
    }}
    puts("test-metal-i2-contracts: PASS");
    return 0;
}}
"""
    with tempfile.TemporaryDirectory(prefix="metal-i2-") as td:
        mpath = pathlib.Path(td) / "test_i2.m"
        exe = pathlib.Path(td) / "test_i2"
        mpath.write_text(source)
        subprocess.run(
            [
                "clang", "-fno-objc-arc", "-Wall", "-Wextra", "-Werror",
                "-fsanitize=address,undefined", "-framework", "Foundation",
                str(mpath), "-o", str(exe),
            ],
            check=True,
        )
        subprocess.run([str(exe)], check=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
