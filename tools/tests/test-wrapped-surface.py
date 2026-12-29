#!/usr/bin/env python3
"""Run actual IOSurface import/cache and AIR mirror functions with a modeled GPU.

The IOConnect result and GPU pixel transfers are controlled; this does not exercise
A830 execution. --driver selects a frozen source directory for reverse checks.
"""
import argparse
from pathlib import Path
import runpy
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
body = runpy.run_path(str(Path(__file__).with_name('test-metal-format94.py')))['body']

PREFIX = r'''
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <objc/message.h>
#import <IOSurface/IOSurfaceRef.h>
#include <assert.h>
#include <dlfcn.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "annibale_drawable.h"
#define MIN2(a,b) ((a)<(b)?(a):(b))
#define DIV_ROUND_UP(a,b) (((a)+(b)-1)/(b))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define RWA_BTEX_LOCKED
#define RWA_LOCKED
struct pipe_context { int unused; };
struct pipe_transfer { int unused; };
#define PIPE_MAP_READ 1
struct rwa_buffer_texture;
struct rwa_device { struct pipe_context *pipe; struct rwa_buffer_texture *buffer_textures; unsigned written_buffer_textures, buffer_textures_count; };
struct pipe_resource { unsigned height0,width0,format; };
static inline unsigned util_format_get_nblocksy(unsigned bpp, unsigned h) {
 /* This harness models uncompressed surfaces and uses format as bytes per pixel. */
 assert(bpp == 1 || bpp == 4 || bpp == 8 || bpp == 16);
 return h;
}
static int64_t rw_textures_alive;
struct rwa_buffer { unsigned references; struct rwa_device *device; struct pipe_resource *res; struct pipe_transfer *xfer; void *map,*mirror; size_t size; uint64_t mirror_hash; bool mirror_hashed; };
static inline void *pipe_buffer_map_range(struct pipe_context *p, struct pipe_resource *r, size_t off, size_t len, unsigned usage, struct pipe_transfer **t) { (void)p;(void)r;(void)off;(void)len;(void)usage;(void)t; return NULL; }
static inline void pipe_buffer_unmap(struct pipe_context *p, struct pipe_transfer *t) { (void)p;(void)t; }
#define RW_ONCE(...) do {} while (0)
struct rwa_texture {
 unsigned references; struct rwa_device *device; struct pipe_resource *res;
 struct rwa_texture *storage_owner; struct rwa_buffer_texture *backing;
 char *pixels; const char *format_name;
 bool copy_retry, alias_pending;
 unsigned view_format; bool swizzled; uint8_t sw_r, sw_g, sw_b, sw_a;
};
struct rwa_buffer_texture { struct rwa_texture *texture; struct rwa_buffer *source; size_t offset; unsigned row_bytes; uint64_t hash; bool hashed,written,unlinked; unsigned refs; struct rwa_buffer_texture *next; };
static inline void buffer_texture_clear_written(struct rwa_device *device, struct rwa_buffer_texture *backing) {
 if (backing && backing->written) { backing->written = false; __atomic_fetch_sub(&device->written_buffer_textures, 1u, __ATOMIC_RELEASE); }
}
#define buffer_texture_clear_written_locked buffer_texture_clear_written
static void rwa_texture_destroy(struct rwa_texture *texture) {
    assert(texture->references > 1);
    texture->references--;
}
static void rwa_buffer_destroy(struct rwa_buffer *buffer) {
    assert(buffer->references > 1);
    buffer->references--;
}
static unsigned checks, failures, imports, buffers, released_buffers, released_textures;
static bool reject_buffer, reject_texture, reject_import, no_import;
static int kernel_result;
static bool short_reply, mismatch;
static io_connect_t connection=1;
static struct ann_surface described;
static void check(const char *name,bool ok) { checks++; failures+=!ok; printf("%s %s\n",ok?"PASS":"FAIL",name); }
static void ann_say(char *why,size_t size,const char *fmt,...) { va_list ap;va_start(ap,fmt);vsnprintf(why,size,fmt,ap);va_end(ap); }
#define say ann_say
static void rw_print(const char *fmt,...) { (void)fmt; }
static struct { unsigned refreshes,uploads,unchanged; } upload_count;
static int rwa_texture_write(struct rwa_texture *t,unsigned a,unsigned b,const void *c,const void *d,const void *p,unsigned row,char *why,size_t n) {
 (void)a;(void)b;(void)c;(void)d;(void)why;(void)n;
 unsigned bpp = t->res->format ? t->res->format : 4u;
 for(unsigned y=0;y<t->res->height0;y++) memcpy(t->pixels+y*t->res->width0*bpp,(const char *)p+y*row,t->res->width0*bpp);return 0;
}
static int rwa_texture_read(struct rwa_texture *t,unsigned a,unsigned b,const void *c,const void *d,void *p,unsigned row,char *why,size_t n) {
 (void)a;(void)b;(void)c;(void)d;(void)why;(void)n;
 unsigned bpp = t->res->format ? t->res->format : 4u;
 for(unsigned y=0;y<t->res->height0;y++) memcpy((char *)p+y*row,t->pixels+y*t->res->width0*bpp,t->res->width0*bpp);return 0;
}
static kern_return_t fake_call(io_connect_t c,uint32_t sel,const void *in,size_t ins,void *out,size_t *size) {
 (void)c;(void)sel;(void)in;(void)ins;
 if(kernel_result) return kernel_result;
 memcpy(out,&described,sizeof(described));
 if(mismatch)((struct ann_surface *)out)->pixelFormat='BGRA';
 if(short_reply)*size=1;
 return 0;
}
#define IOConnectCallStructMethod fake_call
#define ANN_REQUEST_SURFACE 0x7e
static io_connect_t ann_shared_connection(void) { return connection; }
static struct rwa_texture direct_texture;
typedef struct rwa_texture *(*ann_import_call)(struct rwa_device *,const struct ann_texture_shape *,int,unsigned,unsigned,char *,size_t);
static struct rwa_texture *test_import(struct rwa_device *d,const struct ann_texture_shape *s,int id,unsigned off,unsigned row,char *why,size_t n) {
 (void)d;(void)s;(void)id;(void)off;(void)row;(void)why;(void)n;imports++;return reject_import?NULL:&direct_texture;
}
static ann_import_call ann_import(void) { return no_import?NULL:test_import; }
static ann_import_call ann_padded_import;
'''

CLASSES = r'''
static void texture_destroy(struct rwa_texture *t) {
 if (!t || t == &direct_texture) return;
 if (t->references > 1) { t->references--; return; }
 if (t->storage_owner) {
  struct rwa_texture *owner = t->storage_owner;
  free(t);
  texture_destroy(owner);
  return;
 }
 if (t->backing) {
  struct rwa_buffer_texture **p=&t->backing->source->device->buffer_textures;
  while(*p && *p!=t->backing)p=&(*p)->next;
  if(*p)*p=(*p)->next;
  buffer_texture_clear_written(t->backing->source->device,t->backing);
  t->backing->source->device->buffer_textures_count--;
  free(t->backing);
 }
 free(t->res);free(t->pixels);free(t);released_textures++;
}
static struct rwa_texture *mock_texture_view(struct rwa_texture *t, unsigned fmt,
 unsigned first_level, unsigned num_levels, char *why, size_t n) {
 (void)first_level; (void)num_levels; (void)why; (void)n;
 if (!t) return NULL;
 struct rwa_texture *v = calloc(1, sizeof(*v));
 v->references = 1;
 v->device = t->device;
 v->res = t->res;
 v->storage_owner = t->storage_owner ? t->storage_owner : t;
 v->storage_owner->references++;
 v->pixels = t->pixels;
 v->format_name = t->format_name;
 v->view_format = fmt;
 return v;
}
static void mock_texture_set_swizzle(struct rwa_texture *t, uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
 if (!t) return;
 t->swizzled = true; t->sw_r = r; t->sw_g = g; t->sw_b = b; t->sw_a = a;
}
static void mock_texture_set_view_slices(struct rwa_texture *t, unsigned type, unsigned first, unsigned count) {
 (void)t; (void)type; (void)first; (void)count;
}
static struct {
 void (*texture_destroy)(struct rwa_texture *);
 struct rwa_texture *(*texture_view)(struct rwa_texture *, unsigned, unsigned, unsigned, char *, size_t);
 void (*texture_set_swizzle)(struct rwa_texture *, uint8_t, uint8_t, uint8_t, uint8_t);
 void (*texture_set_view_slices)(struct rwa_texture *, unsigned, unsigned, unsigned);
 void (*texture_rotate)(void);
 void (*texture_create)(void);
} mesa={
 .texture_destroy=texture_destroy,
 .texture_view=mock_texture_view,
 .texture_set_swizzle=mock_texture_set_swizzle,
 .texture_set_view_slices=mock_texture_set_view_slices,
};
static unsigned rw_g32_probe_limit(void) { return 0; }
static void rw_g32_probe_tex_create(const struct rwa_texture_shape *shape, int surface) {
    (void)shape;
    (void)surface;
    abort();
}
#define rw_combined_yuv(...) nil
#define rw_combined_rgb2p(...) nil
@interface AnnibaleMetalDevice:NSObject { @public struct rwa_device *_mesa; }
- (id)newBufferWithBytesNoCopy:(void *)bytes length:(NSUInteger)n options:(NSUInteger)o deallocator:(void(^)(void *,NSUInteger))block;
- (id)newRotatedTextureWithShape:(const struct rwa_texture_shape *)s iosurface:(void *)f;
- (id)newTextureWithDescriptor:(MTLTextureDescriptor *)d iosurface:(void *)s plane:(NSUInteger)p;
@end
@interface AnnibaleMetalBuffer:NSObject { @public struct rwa_buffer storage; id owner; void(^deallocator)(void *,NSUInteger); }
- (id)newTextureWithDescriptor:(id)d offset:(NSUInteger)o bytesPerRow:(NSUInteger)r;
@end
@interface AnnibaleMetalTexture:NSObject {
@public
 id _owner,_parentTexture,_buffer;
 struct rwa_texture *_texture, *_rotationStorage;
 struct rwa_texture_shape _shape;
 CFTypeRef _iosurface;
 NSUInteger _iosurfacePlane,_bufferOffset,_bufferBytesPerRow;
 NSUInteger _parentRelativeLevel,_parentRelativeSlice;
 MTLTextureSwizzleChannels _swizzle;
 BOOL _hasSwizzle,_memoryless;
}
- (id)initWithAnnibaleDevice:(id)d texture:(struct rwa_texture *)t shape:(const struct rwa_texture_shape *)s iosurface:(CFTypeRef)surface plane:(NSUInteger)p;
- (void)annibaleSetBuffer:(id)b offset:(NSUInteger)o bytesPerRow:(NSUInteger)r;
- (void)annibaleSetSurface:(CFTypeRef)s plane:(NSUInteger)p;
- (void)annibaleApplyDescriptorSwizzle:(id)descriptor;
- (void)annibaleSetRotationStorage:(struct rwa_texture *)storage;
- (id)annibaleViewWithPixelFormat:(NSUInteger)format levels:(NSRange)levels slices:(NSRange)slices type:(NSUInteger)type swizzle:(MTLTextureSwizzleChannels)swizzle;
- (id)buffer;
- (NSUInteger)bufferOffset;
- (NSUInteger)bufferBytesPerRow;
- (NSUInteger)pixelFormat;
- (NSUInteger)usage;
- (MTLTextureSwizzleChannels)swizzle;
@end
@implementation AnnibaleMetalBuffer
- (id)newTextureWithDescriptor:(id)d offset:(NSUInteger)o bytesPerRow:(NSUInteger)r {
 if(reject_texture)return nil;
 struct rwa_texture *t=calloc(1,sizeof(*t)); t->res=calloc(1,sizeof(*t->res));
 t->references=1;
 unsigned bpp = [d pixelFormat] == MTLPixelFormatRGBA32Float ? 16u :
                [d pixelFormat] == MTLPixelFormatRGBA16Float ? 8u :
                [d pixelFormat] == MTLPixelFormatA8Unorm ? 1u : 4u;
 t->res->height0=[d height];t->res->width0=[d width];t->res->format=bpp;t->format_name="copy";
 t->pixels=calloc(t->res->width0*t->res->height0,bpp);
 struct rwa_buffer_texture *b=calloc(1,sizeof(*b));
 *b=(struct rwa_buffer_texture){.refs=1,.texture=t,.source=&storage,.offset=o,.row_bytes=r,.next=storage.device->buffer_textures};
 storage.device->buffer_textures=b;t->backing=b;t->device=storage.device;
 storage.device->buffer_textures_count++;
 char why[256];if(buffer_texture_upload(b,why,sizeof(why))) {texture_destroy(t);return nil;}
 struct rwa_texture_shape s={.pixel_format=[d pixelFormat],.type=MTLTextureType2D,.width=[d width],.height=[d height],.depth=1,.array_length=1,.mip_levels=1,.sample_count=1,.usage=[d usage]};
 AnnibaleMetalTexture *tex=[[AnnibaleMetalTexture alloc] initWithAnnibaleDevice:owner texture:t shape:&s iosurface:NULL plane:0];
 [tex annibaleSetBuffer:self offset:o bytesPerRow:r];
 [tex annibaleApplyDescriptorSwizzle:d];
 return tex;
}
- (void)dealloc {
 rwa_buffer_set_mirror(&storage,NULL);buffer_textures_forget(&storage);
 if(deallocator){deallocator(storage.mirror,storage.size);[deallocator release];}
 free(storage.map);released_buffers++;[super dealloc];
}
@end
'''

MAIN = r'''
static IOSurfaceRef surface(size_t row,size_t offset) {
 IOSurfaceRef s=IOSurfaceCreate((CFDictionaryRef)@{(id)kIOSurfaceWidth:@17,(id)kIOSurfaceHeight:@5,
  (id)kIOSurfaceBytesPerElement:@4,(id)kIOSurfaceBytesPerRow:@(row),(id)kIOSurfaceOffset:@(offset),
  (id)kIOSurfacePixelFormat:@((uint32_t)'2C0h'),(id)kIOSurfaceAllocSize:@(offset+row*5+32)});
 if(!s)abort();
 described=(struct ann_surface){.surface=IOSurfaceGetID(s),.size=IOSurfaceGetAllocSize(s),
 .pixelFormat=IOSurfaceGetPixelFormat(s),.planes=IOSurfaceGetPlaneCount(s)};return s;
}
static void sweep(AnnibaleMetalDevice *dev,MTLTextureDescriptor *d) {
 @autoreleasepool {
 IOSurfaceRef s=surface(256,0);id t=[dev newTextureWithDescriptor:d iosurface:s plane:0];[t release];CFRelease(s);
 }
}
int main(void) { @autoreleasepool {
 struct rwa_device gpu={0};AnnibaleMetalDevice *dev=[AnnibaleMetalDevice new];dev->_mesa=&gpu;
 MTLTextureDescriptor *d=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:65 width:17 height:5 mipmapped:NO];
 d.usage=MTLTextureUsageShaderRead;
 IOSurfaceRef s=surface(128,64);char why[512];struct ann_surface selected;
 check("describe keeps exact Unsupported",(kernel_result=kIOReturnUnsupported,ann_surface_describe(1,1,&selected,why,sizeof(why)))==(int)kIOReturnUnsupported);
 check("take keeps failure contract",ann_surface_take(1,1,&selected,why,sizeof(why))==-1);
 unsigned old=buffers;
 id a=[dev newTextureWithDescriptor:d iosurface:s plane:0];
 check("aligned wrapped import uses buffer",a!=nil && buffers==old+1 && imports==0);
 if(!a)return 1;
 id b=[dev newTextureWithDescriptor:d iosurface:s plane:0];
 check("same surface wrappers share storage",a==b && buffers==old+1);
 AnnibaleMetalTexture *t=a;struct rwa_buffer_texture *back=t->_texture->backing;
 uint8_t *base=(uint8_t *)IOSurfaceGetBaseAddress(s)-64;size_t n=IOSurfaceGetAllocSize(s);
 memset(base,0x5a,n);rwa_buffer_textures_refresh(&gpu);
 check("CPU edits refresh active pixels",t->_texture->pixels[0]==0x5a && t->_texture->pixels[339]==0x5a);
 memset(t->_texture->pixels,0x26,340);back->written=true;gpu.written_buffer_textures++;rwa_buffer_textures_writeback(&gpu);
 bool pixels=true,guards=true;
 for(size_t i=0;i<n;i++) {
  bool active=i>=64 && i<64+128*5 && (i-64)%128<68;
  if(active)pixels&=base[i]==0x26;else guards&=base[i]==0x5a;
 }
 check("GPU completion writes active pixels",pixels);check("writeback preserves prefix suffix padding in model",guards);
 check("second wrapper sees writes",((AnnibaleMetalTexture *)b)->_texture->pixels[0]==0x26);
 d.usage=MTLTextureUsageShaderWrite;
 id c=[dev newTextureWithDescriptor:d iosurface:s plane:0];
 check("wider usage reuses canonical writable wrapper",c==a && ([c usage]&MTLTextureUsageShaderWrite) && buffers==old+1);
 /* Wider usage now reuses a. Make a genuinely distinct peer over the
  * same buffer range before testing alias invalidation and release. */
 AnnibaleMetalBuffer *sharedBuffer = [t buffer];
 AnnibaleMetalTexture *peer = [sharedBuffer newTextureWithDescriptor:d
     offset:[t bufferOffset] bytesPerRow:[t bufferBytesPerRow]];
 check("independent writer aliases the same storage", peer && peer != t &&
       peer->_texture != t->_texture && peer->_texture->backing->source == back->source);
 if (!peer) return 1;
 struct rwa_texture *other=peer->_texture;
 memset(other->pixels,0x39,340);other->backing->written=true;gpu.written_buffer_textures++;
 rwa_buffer_textures_writeback(&gpu);
 check("pending update targets stale wrapper",t->_texture->alias_pending && t->_texture->copy_retry);
 rwa_buffer_textures_refresh(&gpu);
 check("successful refresh retires retry",!t->_texture->alias_pending && !t->_texture->copy_retry);
 check("snapshot references released", back->refs == 1 && back->source->references == 1 &&
       back->texture->references == 1 && other->backing->refs == 1 &&
       other->backing->source->references == 1 && other->references == 1);
 check("canonical wrapper observes completed writes",t->_texture->pixels[0]==0x39 && t->_texture->pixels[339]==0x39);
 [peer release];
 check("releasing the peer leaves the canonical buffer live",
       released_textures==1 && released_buffers==0 && gpu.buffer_textures_count==1);
 [c release];d.usage=MTLTextureUsageShaderRead;
 size_t off=back->offset;back->offset=n;
 check("past-end rows reject",buffer_texture_upload(back,why,sizeof(why))==-1);back->offset=off;
 check("surface retained by live texture",CFGetRetainCount(s)>1);
 [a release];[b release];sweep(dev,d);
 check("unused cache releases buffer once",released_buffers==1 && released_textures==2);
 check("surface retains returned after cache sweep",CFGetRetainCount(s)==1);
 kernel_result=0;imports=0;old=buffers;
 a=[dev newTextureWithDescriptor:d iosurface:s plane:0];
 check("regular aligned import unchanged",a!=nil && imports==1 && buffers==old);[a release];
 const int errors[]={kIOReturnNotFound,kIOReturnNoMemory,kIOReturnNotReady,kIOReturnBadArgument};
 for(unsigned i=0;i<4;i++){kernel_result=errors[i];old=buffers;
  a=[dev newTextureWithDescriptor:d iosurface:s plane:0];
  check("other kernel failure rejects without copy",a==nil && buffers==old);[a release];}
 kernel_result=0;short_reply=true;old=buffers;
 check("malformed reply rejects without copy",[dev newTextureWithDescriptor:d iosurface:s plane:0]==nil && buffers==old);short_reply=false;
 mismatch=true;check("kernel geometry mismatch rejects",[dev newTextureWithDescriptor:d iosurface:s plane:0]==nil);mismatch=false;
 connection=0;check("missing connection rejects",[dev newTextureWithDescriptor:d iosurface:s plane:0]==nil);connection=1;
 no_import=true;check("missing backend rejects",[dev newTextureWithDescriptor:d iosurface:s plane:0]==nil);no_import=false;
 reject_import=true;check("backend allocation failure rejects",[dev newTextureWithDescriptor:d iosurface:s plane:0]==nil);reject_import=false;
 kernel_result=kIOReturnUnsupported;d.width=18;old=buffers;
 check("oversized texture rejects before copy",[dev newTextureWithDescriptor:d iosurface:s plane:0]==nil && buffers==old);d.width=17;
 check("invalid plane rejects before copy",[dev newTextureWithDescriptor:d iosurface:s plane:1]==nil && buffers==old);
 d.pixelFormat=80;check("wrong format rejects",[dev newTextureWithDescriptor:d iosurface:s plane:0]==nil);d.pixelFormat=65;
 reject_buffer=true;check("buffer allocation failure rejects",[dev newTextureWithDescriptor:d iosurface:s plane:0]==nil);reject_buffer=false;
 reject_texture=true;check("texture allocation failure rejects",[dev newTextureWithDescriptor:d iosurface:s plane:0]==nil);reject_texture=false;
 CFRelease(s);

 /* #65: RGBA16Float (8 B/texel) and RGBA32Float (16 B/texel) ShaderWrite IOSurfaces whose
  * 64-byte-aligned rowBytes miss freedreno's 128 B / 256 B image-import pitch alignment must
  * route through rw_surface_through_copy, write back active pixels, and share backing with
  * follow-up narrower-usage reads while leaving RenderTarget-only imports on the direct path. */
 {
  kernel_result = 0; imports = 0;
  IOSurfaceRef f16_38 = IOSurfaceCreate((CFDictionaryRef)@{
   (id)kIOSurfaceWidth:@38, (id)kIOSurfaceHeight:@4, (id)kIOSurfaceBytesPerElement:@8,
   (id)kIOSurfaceBytesPerRow:@320, (id)kIOSurfacePixelFormat:@((uint32_t)'RGhA'),
   (id)kIOSurfaceAllocSize:@(320*4)});
  if (!f16_38) abort();
  described = (struct ann_surface){ .surface=IOSurfaceGetID(f16_38), .size=IOSurfaceGetAllocSize(f16_38),
   .pixelFormat=IOSurfaceGetPixelFormat(f16_38), .planes=IOSurfaceGetPlaneCount(f16_38) };
  MTLTextureDescriptor *fd = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
   width:38 height:4 mipmapped:NO];
  fd.usage = MTLTextureUsageShaderWrite | MTLTextureUsageRenderTarget;
  unsigned b0 = buffers;
  id wtex = [dev newTextureWithDescriptor:fd iosurface:f16_38 plane:0];
  check("#65 38x4 RGBA16Float bpr=320 ShaderWrite routes to copy", wtex != nil && buffers == b0 + 1 && imports == 0);
  /* Follow-up ShaderRead on the same active surface reuses the same copy-backed texture. */
  fd.usage = MTLTextureUsageShaderRead;
  id rtex = [dev newTextureWithDescriptor:fd iosurface:f16_38 plane:0];
  check("#65 active copy reused by follow-up ShaderRead", rtex == wtex && imports == 0);
  /* #71 Contract 2: Follow-up ShaderRead with swapped R/B swizzle shares the SAME backing
   * resource as an rwa_texture_view instead of falling through to unwritten direct import. */
  fd.swizzle = MTLTextureSwizzleChannelsMake(MTLTextureSwizzleBlue, MTLTextureSwizzleGreen,
                                             MTLTextureSwizzleRed, MTLTextureSwizzleAlpha);
  id swtex = [dev newTextureWithDescriptor:fd iosurface:f16_38 plane:0];
  AnnibaleMetalTexture *wt = wtex, *swt = swtex;
  check("#71 swapped-swizzle ShaderRead shares canonical backing without direct import",
        swtex != nil && swtex != wtex && imports == 0 && buffers == b0 + 1 &&
        swt->_parentTexture == wtex && swt->_texture->storage_owner == wt->_texture &&
        swt->_texture->res == wt->_texture->res && swt->_texture->pixels == wt->_texture->pixels &&
        swt->_texture->swizzled && swt->_texture->sw_r == MTLTextureSwizzleBlue &&
        swt->_texture->sw_b == MTLTextureSwizzleRed);
  /* Intra-commit write into wtex is immediately visible through swtex before writeback. */
  memset(wt->_texture->pixels, 0x42, 38 * 4 * 8);
  check("#71 intra-commit write visible through swizzled view before writeback",
        swt->_texture->pixels[0] == 0x42 && swt->_texture->pixels[38 * 4 * 8 - 1] == 0x42);
  /* Second IOSurfaceRef wrapper from IOSurfaceLookup(id) also shares canonical backing. */
  IOSurfaceRef f16_dup = IOSurfaceLookup(IOSurfaceGetID(f16_38));
  if (f16_dup != NULL) {
   id duptex = [dev newTextureWithDescriptor:fd iosurface:f16_dup plane:0];
   AnnibaleMetalTexture *dt = duptex;
   check("#71 IOSurfaceLookup handle shares canonical backing",
         duptex != nil && imports == 0 && buffers == b0 + 1 &&
         dt->_texture->storage_owner == wt->_texture && dt->_texture->pixels == wt->_texture->pixels);
   [duptex release];
   CFRelease(f16_dup);
  }
  fd.swizzle = MTLTextureSwizzleChannelsMake(MTLTextureSwizzleRed, MTLTextureSwizzleGreen,
                                             MTLTextureSwizzleBlue, MTLTextureSwizzleAlpha);
  /* Writeback reaches IOSurface memory cleanly. */
  wt->_texture->backing->written = true; gpu.written_buffer_textures++;
  rwa_buffer_textures_writeback(&gpu);
  uint8_t *p16 = (uint8_t *)IOSurfaceGetBaseAddress(f16_38);
  check("#65 RGBA16Float writeback updates IOSurface memory", p16[0] == 0x42 && p16[320 * 3 + 37 * 8 + 7] == 0x42);
  [swtex release]; [rtex release]; [wtex release];

  /* #71 BGRA8Unorm / BGRA8Unorm_sRGB + unaligned pitch (bpr=160 % 64 != 0): linear write and
   * sRGB + RGB1 swizzle read share one canonical BGRA8Unorm backing texture. */
  {
   IOSurfaceRef bgra34 = IOSurfaceCreate((CFDictionaryRef)@{
    (id)kIOSurfaceWidth:@34, (id)kIOSurfaceHeight:@4, (id)kIOSurfaceBytesPerElement:@4,
    (id)kIOSurfaceBytesPerRow:@160, (id)kIOSurfacePixelFormat:@((uint32_t)'BGRA'),
    (id)kIOSurfaceAllocSize:@(160*4)});
   if (!bgra34) abort();
   described = (struct ann_surface){ .surface=IOSurfaceGetID(bgra34), .size=IOSurfaceGetAllocSize(bgra34),
    .pixelFormat=IOSurfaceGetPixelFormat(bgra34), .planes=IOSurfaceGetPlaneCount(bgra34) };
   MTLTextureDescriptor *bd = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm
    width:34 height:4 mipmapped:NO];
   bd.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
   unsigned bb0 = buffers;
   imports = 0;
   id linTex = [dev newTextureWithDescriptor:bd iosurface:bgra34 plane:0];
   bd.pixelFormat = MTLPixelFormatBGRA8Unorm_sRGB;
   bd.swizzle = MTLTextureSwizzleChannelsMake(MTLTextureSwizzleRed, MTLTextureSwizzleGreen,
                                              MTLTextureSwizzleBlue, MTLTextureSwizzleOne);
   id srgbTex = [dev newTextureWithDescriptor:bd iosurface:bgra34 plane:0];
   AnnibaleMetalTexture *lt = linTex, *st = srgbTex;
   check("#71 BGRA8 linear and sRGB+RGB1 view share canonical backing",
         linTex != nil && srgbTex != nil && buffers == bb0 + 1 && imports == 0 &&
         st->_parentTexture == linTex && st->_texture->storage_owner == lt->_texture &&
         st->_texture->res == lt->_texture->res && st->_texture->view_format == MTLPixelFormatBGRA8Unorm_sRGB &&
         st->_texture->sw_a == MTLTextureSwizzleOne);
   [srgbTex release]; [linTex release];
   CFRelease(bgra34);
  }
  /* Re-bind f16_38 described metadata before follow-up direct import check. */
  described = (struct ann_surface){ .surface=IOSurfaceGetID(f16_38), .size=IOSurfaceGetAllocSize(f16_38),
   .pixelFormat=IOSurfaceGetPixelFormat(f16_38), .planes=IOSurfaceGetPlaneCount(f16_38) };
  /* After releasing copy-backed wrappers, RenderTarget-only (usage=5) still imports directly. */
  fd.usage = MTLTextureUsageShaderRead | MTLTextureUsageRenderTarget;
  imports = 0; b0 = buffers;
  id rt = [dev newTextureWithDescriptor:fd iosurface:f16_38 plane:0];
  check("#65 RenderTarget-only RGBA16Float bpr=320 stays direct import", rt != nil && imports == 1 && buffers == b0);
  [rt release]; CFRelease(f16_38);

  /* 16x4 RGBA16Float bpr=128 (% 128 == 0) with ShaderWrite stays direct import. */
  IOSurfaceRef f16_16 = IOSurfaceCreate((CFDictionaryRef)@{
   (id)kIOSurfaceWidth:@16, (id)kIOSurfaceHeight:@4, (id)kIOSurfaceBytesPerElement:@8,
   (id)kIOSurfaceBytesPerRow:@128, (id)kIOSurfacePixelFormat:@((uint32_t)'RGhA'),
   (id)kIOSurfaceAllocSize:@(128*4)});
  if (!f16_16) abort();
  described = (struct ann_surface){ .surface=IOSurfaceGetID(f16_16), .size=IOSurfaceGetAllocSize(f16_16),
   .pixelFormat=IOSurfaceGetPixelFormat(f16_16), .planes=IOSurfaceGetPlaneCount(f16_16) };
  MTLTextureDescriptor *fd16 = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
   width:16 height:4 mipmapped:NO];
  fd16.usage = MTLTextureUsageShaderWrite | MTLTextureUsageRenderTarget;
  imports = 0; b0 = buffers;
  id d16 = [dev newTextureWithDescriptor:fd16 iosurface:f16_16 plane:0];
  check("#65 16x4 RGBA16Float bpr=128 ShaderWrite stays direct import", d16 != nil && imports == 1 && buffers == b0);
  [d16 release]; CFRelease(f16_16);

  /* 20x2 RGBA32Float bpr=320 (% 256 != 0) with ShaderWrite routes to copy. */
  IOSurfaceRef f32_20 = IOSurfaceCreate((CFDictionaryRef)@{
   (id)kIOSurfaceWidth:@20, (id)kIOSurfaceHeight:@2, (id)kIOSurfaceBytesPerElement:@16,
   (id)kIOSurfaceBytesPerRow:@320, (id)kIOSurfacePixelFormat:@((uint32_t)'RGfA'),
   (id)kIOSurfaceAllocSize:@(320*2)});
  if (!f32_20) abort();
  described = (struct ann_surface){ .surface=IOSurfaceGetID(f32_20), .size=IOSurfaceGetAllocSize(f32_20),
   .pixelFormat=IOSurfaceGetPixelFormat(f32_20), .planes=IOSurfaceGetPlaneCount(f32_20) };
  MTLTextureDescriptor *fd32 = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA32Float
   width:20 height:2 mipmapped:NO];
  fd32.usage = MTLTextureUsageShaderWrite;
  imports = 0; b0 = buffers;
  id w32 = [dev newTextureWithDescriptor:fd32 iosurface:f32_20 plane:0];
  check("#65 20x2 RGBA32Float bpr=320 ShaderWrite routes to copy", w32 != nil && buffers == b0 + 1 && imports == 0);
  [w32 release]; CFRelease(f32_20);
 }
 printf("RESULT checks=%u failures=%u\n",checks,failures);return failures?1:0;
} }
'''


def source(driver, air):
    drawable = (driver / 'annibaledrawable.m').read_text()
    texture = (driver / 'annibalemetal_texture.inc').read_text()
    metal = (driver / 'annibalemetal.m').read_text()
    mir = (air / 'air_metal_texture.inc').read_text()
    code = PREFIX + body(metal, 'struct rwa_texture_shape {') + ';\n'
    code += '\nstatic const char *\n' + body(texture, 'rw_shape_text(') + '\n'
    # Use definitions, not the forward declarations above the mirror code.
    for kind, name in [('size_t', 'buffer_texture_span'), ('uintptr_t', 'buffer_host_memory'),
                       ('bool', 'buffer_textures_alias'),
                       ('void', 'buffer_texture_invalidate_peers')]:
        code += '\n' + body(mir, 'static ' + kind + '\n' + name + '(') + '\n'
    if 'struct rwa_btex_pin {' in mir:
        code += 'static bool\n' + body(mir, 'rwa_try_retain_u(') + '\n'
        code += body(mir, 'struct rwa_btex_pin {') + ';\n'
        code += 'static unsigned\n' + body(mir, 'buffer_textures_collect(') + '\n'
        code += 'static void\n' + body(mir, 'buffer_textures_release(') + '\n'
    for ret, marker in [('static bool','mirror_read('), ('static void','buffer_mirror_pull('),
        ('void','rwa_buffer_set_mirror(struct rwa_buffer *buffer, void *mirror)\n{'),
        ('static char *','buffer_texture_bytes('), ('static uint64_t','rows_hash('),
        ('static int','buffer_texture_upload('), ('static int','buffer_texture_download('),
        ('static void','buffer_textures_forget('), ('void','rwa_buffer_textures_refresh('),
        ('void','rwa_buffer_textures_writeback(')]:
        code += '\n' + ret + '\n' + body(mir, marker) + '\n'
    code += CLASSES
    for marker in ['ann_surface_call(', 'ann_surface_describe(', 'ann_surface_take(']:
        code += '\nint\n' + body(drawable, marker) + '\n'
    code += drawable[drawable.index('struct ann_format {'):drawable.index('/* IOSurface offsets')]
    for ret, marker in [('uint32_t','ann_surface_id('), ('int','ann_surface_fits_adreno('),
        ('int','ann_surface_plane('), ('struct rwa_texture *','ann_texture_for_surface(')]:
        code += '\n' + ret + '\n' + body(drawable,marker) + '\n'
    code += '\nstatic id\n' + body(texture,'rw_surface_through_copy(') + '\n'
    code += '@implementation AnnibaleMetalDevice\n'
    code += '- (id)newRotatedTextureWithShape:(const struct rwa_texture_shape *)s iosurface:(void *)f { (void)s; (void)f; abort(); }\n'
    code += r'''
- (id)newBufferWithBytesNoCopy:(void *)bytes length:(NSUInteger)n options:(NSUInteger)o deallocator:(void(^)(void *,NSUInteger))block {
 (void)o;if(reject_buffer)return nil;buffers++;
 AnnibaleMetalBuffer *b=[AnnibaleMetalBuffer new];b->owner=self;
 b->storage=(struct rwa_buffer){.references=1,.device=_mesa,.size=n,.map=malloc(n)};
 memcpy(b->storage.map,bytes,n);rwa_buffer_set_mirror(&b->storage,bytes);b->deallocator=[block copy];return b;
}
'''
    code += body(texture,'- (id)newTextureWithDescriptor:(MTLTextureDescriptor *)d iosurface:') + '\n@end\n'
    code += '@implementation AnnibaleMetalTexture\n'
    for marker in ['- (instancetype)initWithAnnibaleDevice:', '- (void)dealloc', '- (void)annibaleSetBuffer:',
        '- (void)annibaleApplyDescriptorSwizzle:', '- (void)annibaleSetSurface:',
        '- (void)annibaleSetRotationStorage:', '- (id)annibaleViewWithPixelFormat:',
        '- (id)buffer', '- (NSUInteger)bufferOffset', '- (NSUInteger)bufferBytesPerRow',
        '- (NSUInteger)pixelFormat', '- (NSUInteger)usage', '- (MTLTextureSwizzleChannels)swizzle']:
        code += body(texture,marker) + '\n'
    return code + '@end\n' + MAIN


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--driver',type=Path,default=ROOT/'tools/userland-driver')
    parser.add_argument('--air',type=Path,default=ROOT.parent/'hackios-xnu-userland/tools/mesa/air')
    args=parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='wrapped-surface-') as tmp:
        p=Path(tmp);(p/'test.m').write_text(source(args.driver,args.air))
        subprocess.run(['xcrun','-sdk','macosx','clang','-fno-objc-arc','-fblocks','-fsanitize=address,undefined',
            '-Wno-unused-function','-Wno-unused-variable','-framework','Foundation','-framework','Metal',
            '-framework','IOSurface','-framework','IOKit','-I'+str(args.driver),str(p/'test.m'),'-o',str(p/'test')],check=True)
        return subprocess.run([str(p/'test')],timeout=30).returncode

if __name__=='__main__':
    raise SystemExit(main())
