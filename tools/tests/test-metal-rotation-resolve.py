#!/usr/bin/env python3
"""Check production Metal recording and AIR resolve/rotation calls with host fixtures."""
import argparse
from pathlib import Path
import subprocess
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--source-root', type=Path, default=Path(__file__).resolve().parents[2])
parser.add_argument('--air-source', type=Path, default=Path(__file__).resolve().parents[3] /
                    'hackios-xnu-userland/tools/mesa/air')
args = parser.parse_args()
k = args.source_root / 'tools/userland-driver'
b = (k / 'annibalemetal_blit.inc').read_text()
s = (k / 'annibalemetal_renderencoder_spi.inc').read_text()
r = (k / 'annibalemetal_renderencoder.inc').read_text()
t = (k / 'annibalemetal_texture.inc').read_text()
shader_tex = t[t.index('- (struct rwa_texture *)mesaShaderTexture\n'):].split('\n}', 1)[0] + '\n}\n'
view_method = t[t.index('- (id)annibaleViewWithPixelFormat:(NSUInteger)format\n'):].split('\n}\n', 1)[0] + '\n}\n'
rot_getter = t[t.index('- (NSUInteger)rotation {'):].split('\n', 1)[0] + '\n'
rot_setter = t[t.index('- (void)annibaleSetRotationStorage:'):].split('\n}', 1)[0] + '\n}\n'
swizzle_apply = t[t.index('- (void)annibaleApplyDescriptorSwizzle:'):].split('\n}', 1)[0] + '\n}\n'
copy_tex_branch = b[b.index('\tif (work->copyKind == RW_COPY_TEXTURE || work->copyKind == RW_BLIT_TEXTURE) {'):
                    b.index('\tsnprintf(why, why_size, "this compiler library does not implement')]
blit = b[b.index('static void\nrw_record_resolve_blits('):].split('\n}', 1)[0] + '\n}\n'
end = s[s.index('- (void)endEncoding\n'):].split('\n}', 1)[0] + '\n}\n'
rot = r[r.index('- (void)recordRotatedColor:(id)texture load:(BOOL)load\n'):].split('\n}', 1)[0] + '\n}\n'
imported = r[r.index('- (void)recordImportedColorPass:'):].split('\n}', 1)[0] + '\n}\n'
stencil_load = r[r.index('- (void)recordSeparateStencilLoadIfNeeded\n'):].split('\n}', 1)[0] + '\n}\n'
stencil_store = r[r.index('- (void)recordSeparateStencilStoreIfNeeded\n'):].split('\n}', 1)[0] + '\n}\n'
clear = r[r.index('- (void)recordPassClear'):].split('\n}', 1)[0] + '\n}\n'
droppable = r[r.index('- (BOOL)storeMayBeDropped:'):].split('\n}', 1)[0] + '\n}\n'
store_actions = s[s.index('- (void)setColorStoreAction:(NSUInteger)action atIndex:'):
                  s.index('- (void)setColorStoreActionOptions:')]
work_header = (k / 'annibalemetal_work_private.h').read_text()
unstored = ''.join(line + '\n' for line in work_header.splitlines() if line.startswith('#define RW_UNSTORED_'))
spi_helper = s[s.index('static id\nrw_resolve_view('):].split('\n}', 1)[0] + '\n}\n'
spi_methods = s[s.index('- (void)setColorResolveTexture:(id)texture\n'):
                s.index('/*\n * Served by construction')].rstrip()
air_clear = (args.air_source / 'air_metal_clear.inc').read_text()
resolve_helpers = air_clear[air_clear.index('static void\nresolve_blit('):
                           air_clear.index('/* Render-pass clears')]
main = r'''
static void run(bool viaResolve, bool rotates, bool accept, bool alias, bool absent, bool clearOnly) {
  unsigned n0 = destroyed;
  AnnibaleMetalCommandBuffer *cb = [AnnibaleMetalCommandBuffer new];
  cb->accept = accept; cb->jobs = [NSMutableArray new];
  Enc *e = [Enc new]; e->_commandBuffer = cb;
  AnnibaleMetalTexture *from = [AnnibaleMetalTexture new];
  AnnibaleMetalTexture *to = alias ? [from retain] : [AnnibaleMetalTexture new];
  if (!alias) to->rotates = rotates;
  e->_colorCount = 1;
  e->_clears = clearOnly;
  e->_color[0] = absent ? nil : from;
  if (viaResolve) {
    e->_resolve[0] = [to retain];
    e->_resolveYInvertMask = 1;
  } else {
    e->_resolveTo[0] = [to retain];
  }
  [to release];
  rotates = rotates && !alias;
  [e endEncoding]; [e endEncoding];
  assert(e->_resolveTo[0] == nil);
  bool clearWork = clearOnly || (viaResolve && !absent && !alias);
  bool copyBlit = !viaResolve && !absent;
  bool rotateStore = rotates && !absent;
  NSUInteger want = !accept ? 0 : clearWork + copyBlit + rotateStore;
  assert([cb->jobs count] == want);
  if (want && clearWork) {
    AnnibaleMetalWork *first = cb->jobs[0];
    assert(first->copyKind == RW_COPY_CLEAR);
    if (viaResolve && !absent) {
      assert(first->resolve[0] == e->_resolve[0]);
      assert(first->resolveYInvertMask == 1);
    }
  }
  if (want && copyBlit) assert(((AnnibaleMetalWork *)cb->jobs[clearWork])->copyKind == RW_BLIT_TEXTURE);
  if (want && rotateStore) assert(((AnnibaleMetalWork *)[cb->jobs lastObject])->copyKind == RW_COPY_ROTATION_STORE);
  [e->_resolve[0] release]; [e release]; [from release]; [cb release];
  assert(destroyed - n0 == (alias ? 1 : 2));
}
static void imported_order(unsigned action, bool rotates, bool draws) {
  AnnibaleMetalCommandBuffer *cb = [AnnibaleMetalCommandBuffer new];
  cb->accept = true; cb->jobs = [NSMutableArray new];
  Enc *e = [Enc new]; e->_commandBuffer = cb;
  AnnibaleMetalTexture *color = [AnnibaleMetalTexture new]; color->rotates = rotates;
  e->_color[0] = color; e->_colorCount = 1; e->_loadAction[0] = action;
  e->_clears = (action == MTLLoadActionClear);
  assert([cb->jobs count] == 0);
  if (draws) {
    [e recordPassClearBeforeEnding:NO]; [e recordImportedColorPass:YES];
    AnnibaleMetalWork *draw = [AnnibaleMetalWork new]; draw->copyKind = FIXTURE_DRAW;
    [cb recordWork:draw]; [draw release];
  }
  [e endEncoding]; [e endEncoding];
  bool clear = action == MTLLoadActionClear;
  bool load = rotates && draws && action == MTLLoadActionLoad;
  bool store = rotates && (draws || clear);
  assert([cb->jobs count] == clear + load + draws + store);
  unsigned i = 0;
  if (clear || load) assert(((AnnibaleMetalWork *)cb->jobs[i++])->copyKind ==
                            (clear ? RW_COPY_CLEAR : RW_COPY_ROTATION_LOAD));
  if (draws) assert(((AnnibaleMetalWork *)cb->jobs[i++])->copyKind == FIXTURE_DRAW);
  if (store) assert(((AnnibaleMetalWork *)cb->jobs[i])->copyKind == RW_COPY_ROTATION_STORE);
  [e release]; [color release]; [cb release];
}
static void spi_contract(void) {
  AnnibaleMetalTexture *from = [AnnibaleMetalTexture new];
  AnnibaleMetalTexture *to = [AnnibaleMetalTexture new];
  from->samples = 4; to->samples = 1;
  Enc *e = [Enc new];
  e->_attachment[0] = [from retain];
  e->_color[0] = [to retain];
  e->_resolveTo[0] = [to retain];
  e->_directResolveMask = 1;
  rw_one_sample_enabled = true;
  [e setColorResolveTexture:to slice:0 depthPlane:0 level:0 yInvert:YES atIndex:0];
  assert(e->_color[0] == from && e->_directResolveMask == 0);
  assert(e->_resolve[0] == to && e->_resolveTo[0] == nil);
  assert(e->_resolveYInvertMask == 1);
  [e setColorResolveTexture:to slice:0 depthPlane:0 level:0 yInvert:NO atIndex:0];
  assert(e->_resolve[0] == nil && e->_resolveTo[0] == to);
  assert(e->_resolveYInvertMask == 0);
  [e->_color[0] release]; [e->_resolve[0] release];
  [e->_resolveTo[0] release]; [e->_attachment[0] release];
  [e release]; [from release]; [to release];

  from = [AnnibaleMetalTexture new]; to = [AnnibaleMetalTexture new];
  from->samples = 4; to->samples = 1;
  e = [Enc new];
  e->_attachment[0] = [from retain];
  e->_color[0] = [from retain];
  rw_one_sample_enabled = false;
  [e setColorResolveTexture:to slice:0 depthPlane:0 level:0 yInvert:NO atIndex:0];
  assert(e->_resolve[0] == to && e->_resolveTo[0] == nil);
  assert(e->_resolveYInvertMask == 0);
  [e->_color[0] release]; [e->_resolve[0] release];
  [e->_attachment[0] release]; [e release]; [from release]; [to release];

  from = [AnnibaleMetalTexture new]; to = [AnnibaleMetalTexture new];
  from->samples = 1; to->samples = 1;
  e = [Enc new];
  e->_attachment[0] = [from retain];
  e->_color[0] = [from retain];
  e->_resolve[0] = [to retain];
  e->_resolveYInvertMask = 1;
  [e setColorResolveTexture:nil slice:0 depthPlane:0 level:0 yInvert:YES atIndex:0];
  assert(e->_resolve[0] == nil && e->_resolveTo[0] == nil);
  assert(e->_resolveYInvertMask == 0 && e->_color[0] == from);
  [e->_color[0] release]; [e->_resolve[0] release];
  [e->_attachment[0] release]; [e release]; [from release]; [to release];
}
/* What a pass does not store is told to its last draw, unless something still reads the attachment. */
static unsigned unstored(unsigned action, unsigned late, int resolve, bool surface, unsigned samples, int draws) {
  AnnibaleMetalCommandBuffer *cb = [AnnibaleMetalCommandBuffer new];
  cb->accept = true; cb->jobs = [NSMutableArray new];
  Enc *e = [Enc new]; e->_commandBuffer = cb;
  AnnibaleMetalTexture *color = [AnnibaleMetalTexture new], *aux = [AnnibaleMetalTexture new], *to = [AnnibaleMetalTexture new];
  aux->surface = surface; aux->samples = samples;
  e->_colorCount = 2;
  e->_color[0] = e->_attachment[0] = color; e->_color[1] = e->_attachment[1] = aux;
  [e setColorStoreAction:action atIndex:1];
  if (late != action) [e setColorStoreAction:late atIndex:1];
  if (resolve == 1) e->_resolve[1] = to;
  if (resolve == 2) e->_resolveTo[1] = [to retain];
  AnnibaleMetalWork *first = nil, *last = nil;
  for (int i = 0; i < draws; i++) {
    AnnibaleMetalWork *draw = [AnnibaleMetalWork new]; draw->copyKind = FIXTURE_DRAW; draw->colorCount = 2;
    [cb recordWork:draw]; [e->_lastDraw release]; e->_lastDraw = draw;
    if (i == 0) first = draw;
    last = draw;
  }
  [e endEncoding];
  assert(e->_lastDraw == nil && (draws < 2 || first->discards == 0));
  unsigned got = last != nil ? last->discards : 0;
  [e release]; [color release]; [aux release]; [to release]; [cb release];
  return got;
}
static void store_contract(void) {
  assert(unstored(MTLStoreActionDontCare, MTLStoreActionDontCare, 0, false, 1, 3) == RW_UNSTORED_COLOR(1));
  assert(unstored(MTLStoreActionDontCare, MTLStoreActionDontCare, 0, false, 1, 1) == RW_UNSTORED_COLOR(1));
  assert(unstored(MTLStoreActionDontCare, MTLStoreActionDontCare, 0, false, 1, 0) == 0);
  assert(unstored(MTLStoreActionStore, MTLStoreActionStore, 0, false, 1, 2) == 0);
  assert(unstored(MTLStoreActionDontCare, MTLStoreActionStore, 0, false, 1, 2) == 0);
  assert(unstored(MTLStoreActionStore, MTLStoreActionDontCare, 0, false, 1, 2) == RW_UNSTORED_COLOR(1));
  assert(unstored(MTLStoreActionDontCare, MTLStoreActionDontCare, 1, false, 1, 2) == 0);
  assert(unstored(MTLStoreActionDontCare, MTLStoreActionDontCare, 2, false, 1, 2) == 0);
  assert(unstored(MTLStoreActionDontCare, MTLStoreActionDontCare, 0, true, 1, 2) == 0);
  assert(unstored(MTLStoreActionDontCare, MTLStoreActionDontCare, 0, false, 4, 2) == 0);
  Enc *e = [Enc new];
  e->_storeDiscards = RW_UNSTORED_DEPTH_STENCIL; [e setDepthStoreAction:MTLStoreActionDontCare];
  assert(e->_storeDiscards == RW_UNSTORED_DEPTH_STENCIL);
  [e setStencilStoreAction:MTLStoreActionStore]; assert(e->_storeDiscards == 0);
  [e setColorStoreAction:MTLStoreActionDontCare atIndex:9]; assert(e->_storeDiscards == 0);
  [e release];
}
static void shader_copy_contract(void) {
  struct rwa_texture logical_a = { .id = 1 }, storage_a = { .id = 2 }, logical_b = { .id = 3 };
  AnnibaleMetalTexture *rot = [AnnibaleMetalTexture new];
  rot->_texture = &logical_a;
  rot->_rotationStorage = &storage_a;
  AnnibaleMetalTexture *plain = [AnnibaleMetalTexture new];
  plain->_texture = &logical_b;
  assert([rot mesaTexture] == &logical_a);
  assert([rot mesaShaderTexture] == &storage_a);
  assert([plain mesaShaderTexture] == &logical_b);
  AnnibaleMetalWork *w = [AnnibaleMetalWork new];
  w->textures[0] = rot; w->textures[1] = plain; w->textureCount = 2;
  char why[64] = {0};
  w->copyKind = RW_COPY_TEXTURE;
  last_copy_src = last_copy_dst = NULL;
  assert(fixture_copy_texture(w, why, sizeof(why)) == 0);
  assert(last_copy_src == &storage_a && last_copy_dst == &logical_b);
  w->copyKind = RW_BLIT_TEXTURE;
  last_copy_src = last_copy_dst = NULL;
  assert(fixture_copy_texture(w, why, sizeof(why)) == 0);
  assert(last_copy_src == &logical_a && last_copy_dst == &logical_b);
  [w release]; [rot release]; [plain release];
}
static void rotated_view_contract(void) {
  struct rwa_texture root_logical = { .id = 100, .live = true };
  struct rwa_texture root_storage = { .id = 200, .live = true };
  struct rwa_texture plain_logical = { .id = 300, .live = true };
  struct rwa_texture_shape rot_shape = {
    .pixel_format = 80, .type = 2, .width = 2622, .height = 1206, .depth = 1,
    .array_length = 1, .mip_levels = 1, .sample_count = 1, .usage = 5,
  };
  struct rwa_texture_shape plain_shape = {
    .pixel_format = 80, .type = 2, .width = 1206, .height = 2622, .depth = 1,
    .array_length = 1, .mip_levels = 1, .sample_count = 1, .usage = 5,
  };
  AnnibaleMetalTexture *rot = [[AnnibaleMetalTexture alloc] initWithAnnibaleDevice:nil
      texture:&root_logical shape:&rot_shape iosurface:NULL plane:0];
  [rot annibaleSetRotationStorage:&root_storage];
  assert([rot rotation] == 3);

  /* Descriptor swizzle on a rotated texture reaches both logical and physical storage. */
  FakeDesc *desc = [FakeDesc new];
  desc->sw = (MTLTextureSwizzleChannels){ 2, 3, 4, 1 };
  [rot annibaleApplyDescriptorSwizzle:desc];
  assert(root_logical.swizzle_calls == 1 && root_logical.sw[3] == 1);
  assert(root_storage.swizzle_calls == 1 && root_storage.sw[3] == 1);
  [desc release];

  /* 1. QuartzCore reinterpreted-surface view (BGRA8Unorm -> BGRA8Unorm_sRGB 81) over a
   * rotated display texture preserves both paired views, slices, swizzle, and rotation=3. */
  live_views = 0; fail_view_target = NULL;
  MTLTextureSwizzleChannels sw = { 2, 3, 4, 1 };
  AnnibaleMetalTexture *srgb = [rot annibaleViewWithPixelFormat:81
      levels:NSMakeRange(0, 1) slices:NSMakeRange(0, 1) type:2 swizzle:sw];
  assert(srgb != nil && live_views == 2);
  assert([srgb rotation] == 3 && [srgb pixelFormat] == 81 && [srgb parentTexture] == rot);
  struct rwa_texture *lv = [srgb mesaTexture];
  struct rwa_texture *sv = [srgb mesaShaderTexture];
  assert(lv != NULL && sv != NULL && lv != sv);
  assert(lv->base == &root_logical && sv->base == &root_storage);
  assert(lv->fmt == 81 && sv->fmt == 81);
  assert(lv->slice_calls == 1 && sv->slice_calls == 1);
  assert(lv->swizzle_calls == 1 && sv->swizzle_calls == 1 && sv->sw[3] == 1);
  assert([srgb annibaleRotationStorage] == sv);

  /* Shader/blit copy reads physical storageView; render-pass resolve uses logicalView. */
  AnnibaleMetalTexture *dst = [[AnnibaleMetalTexture alloc] initWithAnnibaleDevice:nil
      texture:&plain_logical shape:&plain_shape iosurface:NULL plane:0];
  AnnibaleMetalWork *w = [AnnibaleMetalWork new];
  w->textures[0] = srgb; w->textures[1] = dst; w->textureCount = 2;
  char why[64] = {0};
  w->copyKind = RW_COPY_TEXTURE;
  last_copy_src = last_copy_dst = NULL;
  assert(fixture_copy_texture(w, why, sizeof(why)) == 0);
  assert(last_copy_src == sv && last_copy_dst == &plain_logical);
  w->copyKind = RW_BLIT_TEXTURE;
  last_copy_src = last_copy_dst = NULL;
  assert(fixture_copy_texture(w, why, sizeof(why)) == 0);
  assert(last_copy_src == lv && last_copy_dst == &plain_logical);
  [w release];

  /* Rendering into the sRGB view of a rotated surface records load and store rotations. */
  AnnibaleMetalCommandBuffer *cb = [AnnibaleMetalCommandBuffer new];
  cb->accept = true; cb->jobs = [NSMutableArray new];
  Enc *e = [Enc new]; e->_commandBuffer = cb;
  e->_color[0] = srgb; e->_colorCount = 1; e->_loadAction[0] = MTLLoadActionLoad;
  [e recordPassClearBeforeEnding:NO]; [e recordImportedColorPass:YES];
  AnnibaleMetalWork *draw = [AnnibaleMetalWork new]; draw->copyKind = FIXTURE_DRAW;
  [cb recordWork:draw]; [draw release];
  [e endEncoding];
  assert([cb->jobs count] == 3);
  assert(((AnnibaleMetalWork *)cb->jobs[0])->copyKind == RW_COPY_ROTATION_LOAD);
  assert(((AnnibaleMetalWork *)cb->jobs[0])->textures[0] == srgb);
  assert(((AnnibaleMetalWork *)cb->jobs[2])->copyKind == RW_COPY_ROTATION_STORE);
  assert(((AnnibaleMetalWork *)cb->jobs[2])->textures[0] == srgb);
  [e release]; [cb release];

  /* 2. Nested view over the sRGB rotated view also keeps paired physical storage. */
  AnnibaleMetalTexture *nested = [srgb annibaleViewWithPixelFormat:80
      levels:NSMakeRange(0, 1) slices:NSMakeRange(0, 1) type:2 swizzle:sw];
  assert(nested != nil && live_views == 4 && [nested rotation] == 3);
  assert([nested mesaTexture]->base == lv && [nested mesaShaderTexture]->base == sv);
  [nested release];
  assert(live_views == 2);

  /* 3. Physical storage view failure destroys logical view and returns nil (no leak). */
  fail_view_target = &root_storage;
  AnnibaleMetalTexture *failed = [rot annibaleViewWithPixelFormat:81
      levels:NSMakeRange(0, 1) slices:NSMakeRange(0, 1) type:2 swizzle:sw];
  assert(failed == nil && live_views == 2);
  fail_view_target = NULL;

  /* 4. Non-rotated texture view keeps _rotationStorage == NULL and rotation == 0. */
  AnnibaleMetalTexture *plainView = [dst annibaleViewWithPixelFormat:81
      levels:NSMakeRange(0, 1) slices:NSMakeRange(0, 1) type:2
      swizzle:(MTLTextureSwizzleChannels){ 2, 3, 4, 5 }];
  assert(plainView != nil && live_views == 3 && [plainView rotation] == 0);
  assert([plainView annibaleRotationStorage] == NULL);
  assert([plainView mesaShaderTexture] == [plainView mesaTexture]);

  [plainView release]; [srgb release]; [dst release]; [rot release];
  assert(live_views == 0);
}
int main(void) { @autoreleasepool {
  store_contract();
  shader_copy_contract();
  rotated_view_contract();
  for (int resolve=0; resolve<2; resolve++) for (int rotate=0; rotate<2; rotate++)
    for (int accept=0; accept<2; accept++) for (int alias=0; alias<2; alias++)
      for (int absent=0; absent<2; absent++) run(resolve, rotate, accept, alias, absent, false);
  run(true, true, true, false, false, true);
  run(false, true, true, false, false, true);
  for (unsigned action = MTLLoadActionDontCare; action <= MTLLoadActionClear; action++)
    for (int rotates = 0; rotates < 2; rotates++)
      for (int draws = 0; draws < 2; draws++) imported_order(action, rotates, draws);
  spi_contract();
} }
'''
pre = r'''
#import <Foundation/Foundation.h>
#include <assert.h>
#include <stdbool.h>
#define RW_ONCE(...) do { } while (0)
static bool rw_log_verbose;
static void rw_print(const char *fmt, ...) { (void)fmt; }
static bool rw_same_texture(id first, id second) { return first == second; }
enum { RW_COPY_TEXTURE, RW_BLIT_TEXTURE, RW_COPY_ROTATION_LOAD, RW_COPY_ROTATION_STORE, RW_COPY_STENCIL_LOAD, RW_COPY_STENCIL_STORE, RW_COPY_CLEAR, RW_COPY_RGB2P_BEGIN, RW_COPY_RGB2P_END, FIXTURE_DRAW };
enum { MTLTextureSwizzleZero = 0, MTLTextureSwizzleOne = 1, MTLTextureSwizzleRed = 2,
       MTLTextureSwizzleGreen = 3, MTLTextureSwizzleBlue = 4, MTLTextureSwizzleAlpha = 5 };
enum { MTLStorageModeMemoryless = 3 };
typedef struct { uint8_t red, green, blue, alpha; } MTLTextureSwizzleChannels;
struct rwa_texture_shape {
  unsigned pixel_format, type, width, height, depth, array_length, mip_levels, sample_count, usage;
};
struct rwa_texture {
  unsigned id, fmt, first_level, num_levels, slice_calls, swizzle_calls;
  uint8_t sw[4];
  struct rwa_texture *base;
  bool live, heap;
};
static struct rwa_texture *last_copy_src, *last_copy_dst, *fail_view_target;
static unsigned live_views, next_view_id = 1000;
static bool rw_sync_draws(void) { return false; }
static const char *rw_shape_text(const struct rwa_texture_shape *s, char *b, size_t n) {
  snprintf(b, n, "%ux%u fmt=%u", s->width, s->height, s->pixel_format); return b;
}
static struct rwa_texture *fixture_texture_view(struct rwa_texture *base, unsigned fmt,
                                                unsigned first, unsigned num, char *why, size_t n) {
  if (base == fail_view_target) { snprintf(why, n, "injected view failure"); return NULL; }
  struct rwa_texture *v = calloc(1, sizeof(*v));
  v->id = next_view_id++; v->fmt = fmt; v->first_level = first; v->num_levels = num;
  v->base = base; v->live = true; v->heap = true;
  live_views++;
  return v;
}
static void fixture_texture_destroy(struct rwa_texture *t) {
  if (!t || !t->heap) return;
  assert(t->live && live_views > 0);
  t->live = false; live_views--;
  free(t);
}
static void fixture_set_view_slices(struct rwa_texture *t, unsigned ty, unsigned first, unsigned len) {
  (void)ty; (void)first; (void)len; if (t) t->slice_calls++;
}
static void fixture_set_swizzle(struct rwa_texture *t, uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
  if (!t) return;
  t->swizzle_calls++; t->sw[0] = r; t->sw[1] = g; t->sw[2] = b; t->sw[3] = a;
}
static int fixture_texture_copy(struct rwa_texture *src, unsigned sl, unsigned ss, const unsigned so[3],
                                struct rwa_texture *dst, unsigned dl, unsigned ds, const unsigned d0[3],
                                const unsigned sz[3], char *why, size_t n) {
  (void)sl; (void)ss; (void)so; (void)dl; (void)ds; (void)d0; (void)sz; (void)why; (void)n;
  last_copy_src = src; last_copy_dst = dst; return 0;
}
static struct {
  int (*texture_copy_nowait)(struct rwa_texture *, unsigned, unsigned, const unsigned[3],
                             struct rwa_texture *, unsigned, unsigned, const unsigned[3],
                             const unsigned[3], char *, size_t);
  int (*texture_copy)(struct rwa_texture *, unsigned, unsigned, const unsigned[3],
                      struct rwa_texture *, unsigned, unsigned, const unsigned[3],
                      const unsigned[3], char *, size_t);
  struct rwa_texture *(*texture_view)(struct rwa_texture *, unsigned, unsigned, unsigned, char *, size_t);
  void (*texture_destroy)(struct rwa_texture *);
  void (*texture_set_view_slices)(struct rwa_texture *, unsigned, unsigned, unsigned);
  void (*texture_set_swizzle)(struct rwa_texture *, uint8_t, uint8_t, uint8_t, uint8_t);
} mesa = {
  .texture_copy_nowait = fixture_texture_copy, .texture_copy = fixture_texture_copy,
  .texture_view = fixture_texture_view, .texture_destroy = fixture_texture_destroy,
  .texture_set_view_slices = fixture_set_view_slices, .texture_set_swizzle = fixture_set_swizzle,
};
enum { MTLLoadActionDontCare, MTLLoadActionLoad, MTLLoadActionClear };
enum { MTLStoreActionDontCare, MTLStoreActionStore };
enum { MTLTextureType1DArray = 1, MTLTextureType2DArray = 3, MTLTextureTypeCubeArray = 6, MTLTextureType3D = 7 };
''' + unstored + r'''
@interface MTLTextureDescriptor : NSObject
- (NSUInteger)storageMode;
- (MTLTextureSwizzleChannels)swizzle;
@end
@interface FakeDesc : NSObject { @public MTLTextureSwizzleChannels sw; NSUInteger mode; }
- (NSUInteger)storageMode;
- (MTLTextureSwizzleChannels)swizzle;
@end
@implementation FakeDesc
- (NSUInteger)storageMode { return mode; }
- (MTLTextureSwizzleChannels)swizzle { return sw; }
@end
@protocol MTLTexture
- (NSUInteger)width;
- (NSUInteger)height;
- (NSUInteger)sampleCount;
- (NSUInteger)pixelFormat;
- (NSUInteger)textureType;
- (id)newTextureViewWithPixelFormat:(NSUInteger)format textureType:(NSUInteger)type
                             levels:(NSRange)levels slices:(NSRange)slices;
- (id)parentTexture;
@end
static unsigned destroyed;
@interface AnnibaleMetalTexture : NSObject<MTLTexture> {
  @public bool rotates, surface; unsigned samples;
  id _owner;
  struct rwa_texture *_texture, *_rotationStorage;
  struct rwa_texture_shape _shape;
  void *_iosurface;
  NSUInteger _iosurfacePlane;
  id _parentTexture;
  NSUInteger _parentRelativeLevel, _parentRelativeSlice;
  MTLTextureSwizzleChannels _swizzle;
  BOOL _hasSwizzle, _memoryless;
}
- (instancetype)initWithAnnibaleDevice:(id)device texture:(struct rwa_texture *)texture
                                 shape:(const struct rwa_texture_shape *)shape
                             iosurface:(void *)iosurface plane:(NSUInteger)plane;
- (struct rwa_texture *)mesaTexture;
- (void *)annibaleRotationStorage;
@end
@implementation AnnibaleMetalTexture
- (instancetype)initWithAnnibaleDevice:(id)device texture:(struct rwa_texture *)texture
                                 shape:(const struct rwa_texture_shape *)shape
                             iosurface:(void *)iosurface plane:(NSUInteger)plane {
  self = [super init];
  if (self == nil) { mesa.texture_destroy(texture); return nil; }
  _owner = device; _texture = texture; _shape = *shape; _iosurface = iosurface; _iosurfacePlane = plane;
  return self;
}
- (NSUInteger)width { return _shape.width ? _shape.width : 80; }
- (NSUInteger)pixelFormat { return _shape.pixel_format ? _shape.pixel_format : 80; }
- (NSUInteger)height { return _shape.height ? _shape.height : 48; }
- (NSUInteger)sampleCount { return samples ? samples : 1; }
- (NSUInteger)textureType { return _shape.type ? _shape.type : 2; }
- (id)newTextureViewWithPixelFormat:(NSUInteger)format textureType:(NSUInteger)type
                             levels:(NSRange)levels slices:(NSRange)slices {
  (void)format; (void)type; (void)levels; (void)slices; return nil;
}
- (id)parentTexture { return _parentTexture; }
- (struct rwa_texture *)mesaTexture { return _texture; }
- (void *)annibaleRotationStorage { return rotates ? (void *)self : (void *)_rotationStorage; }
- (void)dealloc {
  if (_texture != NULL && _texture->heap) mesa.texture_destroy(_texture);
  if (_rotationStorage != NULL && _rotationStorage->heap) mesa.texture_destroy(_rotationStorage);
  [_parentTexture release];
  destroyed++; [super dealloc];
}
@end
static BOOL rw_texture_has_iosurface(id texture) { return ((AnnibaleMetalTexture *)texture)->surface; }
@interface AnnibaleMetalWork : NSObject { @public
  unsigned copyKind, textureCount, copyLevels[2], copySlices[2], copyOrigins[2][3], copySize[3];
  id textures[2], color[8], resolve[8], depth, stencil, depthStencilState;
  unsigned colorCount, discards; float clearColor[8][4], clearDepth;
  unsigned clearStencil; BOOL clears, clearsDepth, clearsStencil;
  unsigned resolveYInvertMask;
  bool retained;
}
- (void)setResolveTexture:(id)texture atIndex:(unsigned)index;
@end
@implementation AnnibaleMetalWork
- (void)retainResources {
  retained = true;
  for (unsigned i=0;i<textureCount;i++) [textures[i] retain];
  for (unsigned i=0;i<colorCount;i++) [resolve[i] retain];
}
- (void)setResolveTexture:(id)texture atIndex:(unsigned)index {
  if (index >= 8 || index >= colorCount) return;
  if (retained) { [texture retain]; [resolve[index] release]; }
  resolve[index] = texture;
}
- (void)dealloc {
  if (retained) {
    for (unsigned i=0;i<textureCount;i++) [textures[i] release];
    for (unsigned i=0;i<colorCount;i++) [resolve[i] release];
  }
  [super dealloc];
}
@end
@interface AnnibaleMetalCommandBuffer : NSObject { @public NSMutableArray *jobs; bool accept; }
- (void)recordWork:(AnnibaleMetalWork *)w;
@end
@implementation AnnibaleMetalCommandBuffer
- (void)recordWork:(AnnibaleMetalWork *)w { if (accept) { [w retainResources]; [jobs addObject:w]; } }
- (void)dealloc { [jobs release]; [super dealloc]; }
@end
static bool rw_one_sample_enabled = true;
static bool rw_one_sample(void) { return rw_one_sample_enabled; }
@interface Base : NSObject
- (void)endEncoding;
@end
@implementation Base
- (void)endEncoding {}
@end
@interface Enc : Base { @public
  AnnibaleMetalCommandBuffer *_commandBuffer;
  unsigned _colorCount, _colorLevel[8], _colorSlice[8], _resolveLevel[8], _resolveSlice[8];
  id _attachment[8], _color[8], _resolve[8], _resolveTo[8], _depth, _stencil, _depthStencilState;
  unsigned _discards, _dontCareInitialMask, _passFbfetchMask, _colorStoreSuppressedResolveMask;
  unsigned _clearStencil; float _clearColor[8][4], _clearDepth;
  unsigned _loadAction[8], _directResolveMask, _resolveYInvertMask, _storeDiscards;
  uint8_t _stencilLoadAction, _stencilStoreAction;
  AnnibaleMetalWork *_firstPassWork, *_lastDraw;
  BOOL _ended, _clears, _clearsDepth, _clearsStencil, _importedColorPassBegun;
  BOOL _separateStencil, _separateStencilLoaded, _stencilPassTouched;
}
- (void)setColorResolveTexture:(id)texture slice:(NSUInteger)slice
                     depthPlane:(NSUInteger)depthPlane level:(NSUInteger)level
                       yInvert:(BOOL)yInvert atIndex:(NSUInteger)index;
- (BOOL)storeMayBeDropped:(NSUInteger)i;
@end
'''
backend = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#define RWA_LOCKED
#define DIV_ROUND_UP(n,d) (((n)+(d)-1)/(d))
#define say snprintf
enum pipe_format {
    PIPE_FORMAT_B8G8R8A8_UNORM = 1,
    PIPE_FORMAT_R8G8B8A8_UNORM = 2,
    PIPE_FORMAT_B8G8R8A8_SRGB = 3,
    PIPE_FORMAT_R8G8B8A8_SRGB = 4,
};
enum { PIPE_BIND_SHADER_IMAGE=1, PIPE_IMAGE_ACCESS_READ=1, PIPE_IMAGE_ACCESS_WRITE=2,
       PIPE_BARRIER_FRAMEBUFFER=1, PIPE_BARRIER_IMAGE=2, PIPE_BARRIER_TEXTURE=4,
       MESA_SHADER_COMPUTE=1, PIPE_SHADER_IR_NIR=1, PIPE_MASK_RGBA=15, PIPE_TEX_FILTER_NEAREST=0,
       PIPE_TEXTURE_2D=2, PIPE_BIND_RENDER_TARGET=4,
       PIPE_BIND_SAMPLER_VIEW=8, PIPE_USAGE_DEFAULT=1 };
struct pipe_resource {
    unsigned nr_samples, width0, height0, depth0, array_size, format, bind, target,
             last_level, usage;
};
struct box { int x,y,z,width,height,depth; };
struct end { struct pipe_resource *resource; unsigned level, format; struct box box; };
struct pipe_blit_info { struct end src,dst; unsigned mask, filter; };
struct pipe_image_view { struct pipe_resource *resource; unsigned format, access, shader_access; };
struct pipe_grid_info { unsigned work_dim, block[3], grid[3]; };
struct pipe_compute_state { unsigned ir_type; void *prog; };
struct pipe_context {
    void (*blit)(struct pipe_context *, const struct pipe_blit_info *);
    void (*memory_barrier)(struct pipe_context *, unsigned);
    void (*bind_compute_state)(struct pipe_context *, void *);
    void *(*create_compute_state)(struct pipe_context *, const struct pipe_compute_state *);
    void (*set_shader_images)(struct pipe_context *, unsigned, unsigned, unsigned, unsigned, const struct pipe_image_view *);
    void (*launch_grid)(struct pipe_context *, const struct pipe_grid_info *);
};
struct pipe_screen;
struct pipe_screen {
    struct pipe_resource *(*resource_create)(struct pipe_screen *, const struct pipe_resource *);
};
struct rwa_device {
    struct pipe_context *pipe;
    void *rotation_csos[2], *nir_options;
    struct pipe_screen *screen;
    bool software;
};
struct rwa_texture_shape { unsigned width, height, pixel_format; };
struct rwa_texture {
    struct rwa_device *device;
    struct pipe_resource *res;
    struct rwa_texture_shape shape;
    unsigned first_level, first_layer;
    bool imported;
};
struct rwa_draw {
    struct rwa_texture **color, **resolve;
    unsigned color_count, resolve_yinvert_mask;
};
typedef int nir_shader;
static int shaders[2];
static bool reject_compile, reading;
static char seq[64]; static unsigned used;
static void step(char c) { seq[used++] = c; seq[used] = 0; }
static void reset(void) { used=0; seq[0]=0; }
static nir_shader *rotation_shader(void *options, bool load) { (void)options; return &shaders[load]; }
static void finalize_for_gallium(nir_shader *s, void *screen, bool software) {
    (void)s; (void)screen; (void)software;
}
static enum pipe_format texture_format(struct rwa_texture *t) { return (enum pipe_format)t->shape.pixel_format; }
static bool texture_require_backing(struct rwa_texture *t, const char *kind, char *why, size_t n) {
    (void)kind; (void)why; (void)n; return t->res != NULL;
}
static void texture_written(struct rwa_texture *t) { assert(t->res); step('W'); }
static struct pipe_blit_info blits[4]; static unsigned blit_count;
static void blit(struct pipe_context *p, const struct pipe_blit_info *b) {
    (void)p; assert(blit_count < 4 && b->mask == PIPE_MASK_RGBA);
    blits[blit_count++] = *b;
    step('R');
}
struct pipe_resource stages[4]; static unsigned stage_count;
static struct pipe_resource *create_stage(struct pipe_screen *s, const struct pipe_resource *t) {
    (void)s; assert(stage_count < 4); stages[stage_count] = *t; stages[stage_count].nr_samples = 1;
    return &stages[stage_count++];
}
static void pipe_resource_reference(struct pipe_resource **dst, struct pipe_resource *src) {
    (void)src; assert(*dst != NULL); *dst = NULL;
}
static void barrier(struct pipe_context *p, unsigned mask) { (void)p; assert(mask==7); step('B'); }
static void bind(struct pipe_context *p, void *cso) {
    (void)p; if (cso) assert(cso == &shaders[reading]); step(cso ? 'S' : 's');
}
static void *create(struct pipe_context *p, const struct pipe_compute_state *s) {
    (void)p; assert(s->prog == &shaders[reading]); return reject_compile ? NULL : s->prog;
}
static void images(struct pipe_context *p, unsigned shader, unsigned start, unsigned n, unsigned unbind,
                   const struct pipe_image_view *v) {
    (void)p; assert(shader == MESA_SHADER_COMPUTE && start == 0);
    if (!v) { assert(!n && unbind == 2); step('i'); return; }
    assert(n == 2 && !unbind && v[0].resource->width0 == 19 && v[1].resource->width0 == 13);
    assert(v[0].access == (reading ? PIPE_IMAGE_ACCESS_WRITE : PIPE_IMAGE_ACCESS_READ));
    assert(v[1].access == (reading ? PIPE_IMAGE_ACCESS_READ : PIPE_IMAGE_ACCESS_WRITE));
    assert(v[0].access == v[0].shader_access && v[1].access == v[1].shader_access);
    step('I');
}
static void launch(struct pipe_context *p, const struct pipe_grid_info *g) {
    (void)p; assert(g->work_dim == 2 && g->block[0] == 8 && g->block[1] == 8 && g->block[2] == 1);
    assert(g->grid[0] == 2 && g->grid[1] == 3 && g->grid[2] == 1); step('D');
}
"""
backend_main = r"""
int main(void) {
    struct pipe_context p={blit,barrier,bind,create,images,launch};
    struct pipe_screen screen={create_stage};
    struct rwa_device d={.pipe=&p,.screen=&screen};
    struct pipe_resource ms={.nr_samples=4,.width0=19,.height0=13,.format=1,
                             .bind=PIPE_BIND_SHADER_IMAGE,.target=PIPE_TEXTURE_2D};
    struct pipe_resource ls={.nr_samples=1,.width0=19,.height0=13,.format=1,
                             .bind=PIPE_BIND_SHADER_IMAGE,.target=PIPE_TEXTURE_2D};
    struct pipe_resource ps={.nr_samples=1,.width0=13,.height0=19,.format=1,
                             .bind=PIPE_BIND_SHADER_IMAGE,.target=PIPE_TEXTURE_2D};
    struct rwa_texture_shape shape={19,13,1};
    struct rwa_texture multi={.device=&d,.res=&ms,.shape=shape};
    struct rwa_texture logical={.device=&d,.res=&ls,.shape=shape};
    struct rwa_texture physical={.device=&d,.res=&ps,.shape={13,19,1}};
    struct rwa_texture *src[]={&multi}, *alias_src[]={&logical}, *dst[]={&logical};
    struct rwa_draw draw={.color=src,.resolve=dst,.color_count=1}; char why[128];

    reset(); blit_count=0;
    assert(!resolve_color_attachments(&p,&draw,false,why,sizeof(why)) && !strcmp(seq,"WR"));
    assert(blit_count==1 && blits[0].src.resource==&ms && blits[0].dst.resource==&ls);
    assert(blits[0].src.box.y==0 && blits[0].src.box.height==13);

    reset();
    assert(!rwa_texture_rotate(&logical,&physical,false,why,sizeof(why)) && !strcmp(seq,"BSIDBisW"));
    reset(); reading=true;
    assert(!rwa_texture_rotate(&logical,&physical,true,why,sizeof(why)) && !strcmp(seq,"BSIDBisW"));

    reset(); draw.resolve=NULL;
    assert(!resolve_color_attachments(&p,&draw,false,why,sizeof(why)) && !used);
    reset(); draw.resolve=dst; ms.nr_samples=1;
    assert(!resolve_color_attachments(&p,&draw,false,why,sizeof(why)) && !used);

    {
        /* A flipped colour store applies only to the attachment redirected through a
         * scratch; resolve yInvert is still decided per attachment. */
        struct pipe_resource ls2={.nr_samples=1,.width0=19,.height0=13,.format=1,
                                  .bind=PIPE_BIND_SHADER_IMAGE,.target=PIPE_TEXTURE_2D};
        struct rwa_texture logical2={.device=&d,.res=&ls2,.shape=shape};
        struct rwa_texture *src2[]={&multi,&logical}, *dst2[]={&logical,&logical2};
        struct rwa_draw draw2={.color=src2,.resolve=dst2,.color_count=2,
                               .resolve_yinvert_mask=3};
        reset(); blit_count=0; ms.nr_samples=4;
        assert(!resolve_color_attachments(&p,&draw2,1,why,sizeof(why)) && !strcmp(seq,"WRWR"));
        assert(blit_count==2);
        assert(blits[0].src.resource==&ms && blits[0].dst.resource==&ls);
        assert(blits[0].src.box.y==0 && blits[0].src.box.height==13);
        assert(blits[1].src.resource==&ls && blits[1].dst.resource==&ls2);
        assert(blits[1].src.box.y==13 && blits[1].src.box.height==-13);
    }

    reset(); blit_count=0; draw.resolve_yinvert_mask=1;
    assert(!resolve_color_attachments(&p,&draw,false,why,sizeof(why)) && !strcmp(seq,"WR"));
    assert(blit_count==1 && blits[0].src.box.y==13 && blits[0].src.box.height==-13);

    reset(); blit_count=0; stage_count=0;
    draw.color=alias_src; draw.resolve=dst;
    assert(!resolve_color_attachments(&p,&draw,false,why,sizeof(why)) && !strcmp(seq,"RRW"));
    assert(blit_count==2 && blits[0].src.resource==&ls && blits[0].dst.resource==&stages[0]);
    assert(blits[0].src.box.y==0 && blits[0].src.box.height==13);
    assert(blits[1].src.resource==&stages[0] && blits[1].dst.resource==&ls);
    assert(blits[1].src.box.y==13 && blits[1].src.box.height==-13);

    reset(); blit_count=0; draw.color=src; draw.resolve=dst; ms.nr_samples=4;
    draw.resolve_yinvert_mask=0; logical.shape.width=20;
    assert(resolve_color_attachments(&p,&draw,false,why,sizeof(why)) == -1 && !used && !blit_count);
    logical.shape.width=19; ls.width0=20;
    assert(rwa_texture_rotate(&logical,&physical,true,why,sizeof(why)) == -1 && !used);
    ls.width0=19; d.rotation_csos[1]=NULL; reject_compile=true;
    assert(rwa_texture_rotate(&logical,&physical,true,why,sizeof(why)) == -1 && !used);
}
"""

def extract(path, marker):
    source = path.read_text()
    return source[source.index(marker):].split('\n}', 1)[0] + '\n}\n'


with tempfile.TemporaryDirectory() as d:
    c = Path(d) / 'test.m'
    c.write_text(pre + '\n@interface AnnibaleMetalTexture (ShaderTex)\n'
                 '- (struct rwa_texture *)mesaShaderTexture;\n'
                 '- (NSUInteger)rotation;\n'
                 '- (void)annibaleSetRotationStorage:(struct rwa_texture *)storage;\n'
                 '- (void)annibaleApplyDescriptorSwizzle:(id)descriptor;\n'
                 '- (id)annibaleViewWithPixelFormat:(NSUInteger)format levels:(NSRange)levels '
                 'slices:(NSRange)slices type:(NSUInteger)type swizzle:(MTLTextureSwizzleChannels)swizzle;\n'
                 '@end\n@implementation AnnibaleMetalTexture (ShaderTex)\n' +
                 shader_tex + rot_getter + rot_setter + swizzle_apply + view_method + '@end\n' +
                 'static int fixture_copy_texture(AnnibaleMetalWork *work, char *why, size_t why_size) {\n' +
                 copy_tex_branch + '\treturn -1;\n}\n' +
                 blit + '\n' + spi_helper + '\n@implementation Enc\n' + rot + imported +
                 stencil_load + stencil_store +
                 clear + end + spi_methods + '\n' + droppable + store_actions + '\n@end\n' + main)
    exe = c.with_suffix('')
    subprocess.run(['clang', '-fno-objc-arc', '-fsanitize=address,undefined', '-framework', 'Foundation', str(c), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
    c = Path(d) / 'backend.c'
    c.write_text(backend + resolve_helpers +
                 extract(args.air_source / 'air_metal_copy.inc', 'int\nrwa_texture_rotate(') + backend_main)
    exe = c.with_suffix('')
    subprocess.run(['clang', '-fsanitize=address,undefined', str(c), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print('PASS: 32 production resolve recording/lifetime combinations, clear-only resolve and load/clear/dont-care ordering')
print('PASS: store actions reach the last draw of a pass, and only where nothing reads the attachment again')
print('PASS: SPI yInvert/copy transitions and AIR single-sample/alias resolve, rotation, staging and refusal controls')
