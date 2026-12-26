/* Copyright (c) 2026 Darwin on annibale contributors
 * SPDX-License-Identifier: MIT
 *
 * Clean-room on-device Metal contract self-test probe for Wave 5 Track I2.
 * Verifies six GPU / AIR / driver contracts via deterministic pixel/buffer readback:
 *   1. threadgroup-zero: static & dynamic threadgroup memory reads zero across dispatches.
 *   2. fbfetch-dontcare: MTLLoadActionDontCare attachment read via [[color(0)]] reads zero
 *      in unwritten regions while preserving earlier draws in the same render pass.
 *   3. scissor-load-store: MTLLoadActionLoad + MTLStoreActionStore with small scissor updates
 *      only the scissored box and preserves surrounding pixels.
 *   4. separate-depth-stencil: separate Depth32Float + Stencil8 textures preserve stencil
 *      values across two render passes (Store -> Load).
 *   5. late-msaa-resolve: late setColorResolveTexture:...yInvert:atIndex: (RGBA8 MSAA ->
 *      BGRA8 1x) resolves and swizzles channels after draw encoding.
 *   6. rotated-srgb-view: BGRA8Unorm_sRGB texture view over BGRA8Unorm encodes linear 0.5
 *      to sRGB (~188) cleanly.
 */

#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

@protocol AnnibaleRenderEncoderResolveSPI <NSObject>
@optional
- (void)setColorResolveTexture:(id<MTLTexture>)texture
                         slice:(NSUInteger)slice
                    depthPlane:(NSUInteger)depthPlane
                         level:(NSUInteger)level
                       yInvert:(BOOL)yInvert
                       atIndex:(NSUInteger)index;
@end

static NSString *const kProbeShaders = @R"MSL(
#include <metal_stdlib>
using namespace metal;

kernel void tg_poison_static(device uint *out [[buffer(0)]],
                             uint tid [[thread_index_in_threadgroup]]) {
    threadgroup uint shared_buf[64];
    shared_buf[tid & 63u] = 0xA5A5A5A5u ^ tid;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    if (tid == 0) out[0] = shared_buf[63];
}

kernel void tg_check_static(device uint *out [[buffer(0)]],
                            constant uint &write_mask [[buffer(1)]],
                            uint tid [[thread_index_in_threadgroup]]) {
    threadgroup uint shared_buf[64];
    uint idx = tid & 63u;
    /* Runtime-gated store prevents Apple's Metal LLVM frontend from folding reads of
     * an unwritten internal addrspace(3) global to undef and eliminating shared_buf. */
    if ((write_mask & 1u) != 0 && (idx & 1u) == 0)
        shared_buf[idx] = 0x11111111u ^ idx;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    out[idx] = shared_buf[idx];
}

kernel void tg_poison_dynamic(device uint *out [[buffer(0)]],
                              threadgroup uint *dyn [[threadgroup(0)]],
                              uint tid [[thread_index_in_threadgroup]]) {
    dyn[tid & 63u] = 0x5A5A5A5Au ^ tid;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    if (tid == 0) out[0] = dyn[63];
}

kernel void tg_check_dynamic(device uint *out [[buffer(0)]],
                             threadgroup uint *dyn [[threadgroup(0)]],
                             uint tid [[thread_index_in_threadgroup]]) {
    out[tid & 63u] = dyn[tid & 63u];
}

struct VOut {
    float4 pos [[position]];
};

vertex VOut tri_full(uint vid [[vertex_id]]) {
    float2 p[3] = { float2(-1.0, -1.0), float2(3.0, -1.0), float2(-1.0, 3.0) };
    VOut o;
    o.pos = float4(p[vid], 0.0, 1.0);
    return o;
}

vertex VOut tri_left_half(uint vid [[vertex_id]]) {
    float2 p[6] = {
        float2(-1.0, -1.0), float2(0.0, -1.0), float2(-1.0, 1.0),
        float2( 0.0, -1.0), float2(0.0,  1.0), float2(-1.0, 1.0),
    };
    VOut o;
    o.pos = float4(p[vid], 0.0, 1.0);
    return o;
}

vertex VOut tri_top_half(uint vid [[vertex_id]]) {
    float2 p[6] = {
        float2(-1.0, 0.0), float2(1.0, 0.0), float2(-1.0, 1.0),
        float2( 1.0, 0.0), float2(1.0, 1.0), float2(-1.0, 1.0),
    };
    VOut o;
    o.pos = float4(p[vid], 0.0, 1.0);
    return o;
}

fragment float4 frag_const(constant float4 &color [[buffer(0)]]) {
    return color;
}

fragment float4 frag_fbfetch_add_blue(float4 cur [[color(0)]]) {
    return float4(cur.r, cur.g, cur.b + 0.25, 1.0);
}
)MSL";

static id<MTLTexture>
make_tex(id<MTLDevice> dev, MTLPixelFormat fmt, NSUInteger w, NSUInteger h,
         NSUInteger samples, MTLTextureUsage usage)
{
    MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:fmt
                                                                                 width:w
                                                                                height:h
                                                                             mipmapped:NO];
    d.textureType = samples > 1 ? MTLTextureType2DMultisample : MTLTextureType2D;
    d.sampleCount = samples;
    d.usage = usage;
    d.storageMode = MTLStorageModeShared;
    return [dev newTextureWithDescriptor:d];
}

static id<MTLRenderPipelineState>
make_render_pso(id<MTLDevice> dev, id<MTLLibrary> lib, NSString *vs, NSString *fs,
                MTLPixelFormat colorFmt, NSUInteger samples,
                MTLPixelFormat depthFmt, MTLPixelFormat stencilFmt)
{
    MTLRenderPipelineDescriptor *d = [[MTLRenderPipelineDescriptor alloc] init];
    d.vertexFunction = [lib newFunctionWithName:vs];
    d.fragmentFunction = [lib newFunctionWithName:fs];
    d.colorAttachments[0].pixelFormat = colorFmt;
    d.rasterSampleCount = samples;
    d.depthAttachmentPixelFormat = depthFmt;
    d.stencilAttachmentPixelFormat = stencilFmt;
    NSError *err = nil;
    id<MTLRenderPipelineState> pso = [dev newRenderPipelineStateWithDescriptor:d error:&err];
    if (!pso) {
        fprintf(stderr, "pipeline %s/%s failed: %s\n", vs.UTF8String, fs.UTF8String,
                err.localizedDescription.UTF8String);
    }
    return pso;
}

static int
test_threadgroup_zero(id<MTLDevice> dev, id<MTLCommandQueue> q, id<MTLLibrary> lib)
{
    NSError *err = nil;
    id<MTLComputePipelineState> pStatic =
        [dev newComputePipelineStateWithFunction:[lib newFunctionWithName:@"tg_poison_static"] error:&err];
    id<MTLComputePipelineState> cStatic =
        [dev newComputePipelineStateWithFunction:[lib newFunctionWithName:@"tg_check_static"] error:&err];
    id<MTLComputePipelineState> pDyn =
        [dev newComputePipelineStateWithFunction:[lib newFunctionWithName:@"tg_poison_dynamic"] error:&err];
    id<MTLComputePipelineState> cDyn =
        [dev newComputePipelineStateWithFunction:[lib newFunctionWithName:@"tg_check_dynamic"] error:&err];
    if (!pStatic || !cStatic || !pDyn || !cDyn) {
        printf("FAIL threadgroup-zero: pipeline build failed\n");
        return 1;
    }
    if (cStatic.staticThreadgroupMemoryLength < 64 * sizeof(uint32_t)) {
        printf("FAIL threadgroup-zero: staticThreadgroupMemoryLength=%lu (< 256)\n",
               (unsigned long)cStatic.staticThreadgroupMemoryLength);
        return 1;
    }

    id<MTLBuffer> poisonBuf = [dev newBufferWithLength:64 * sizeof(uint32_t) options:MTLResourceStorageModeShared];
    id<MTLBuffer> outBuf = [dev newBufferWithLength:64 * sizeof(uint32_t) options:MTLResourceStorageModeShared];
    id<MTLBuffer> modeBuf = [dev newBufferWithLength:sizeof(uint32_t) options:MTLResourceStorageModeShared];
    MTLSize grid = MTLSizeMake(1, 1, 1);
    MTLSize group = MTLSizeMake(64, 1, 1);

    /* Static case 1: write_mask=0 after poison -> all 64 lanes must read 0. */
    *(uint32_t *)modeBuf.contents = 0u;
    memset(outBuf.contents, 0xCC, 64 * sizeof(uint32_t));
    id<MTLCommandBuffer> cb = [q commandBuffer];
    id<MTLComputeCommandEncoder> enc = [cb computeCommandEncoder];
    [enc setComputePipelineState:pStatic];
    [enc setBuffer:poisonBuf offset:0 atIndex:0];
    [enc dispatchThreadgroups:grid threadsPerThreadgroup:group];
    [enc setComputePipelineState:cStatic];
    [enc setBuffer:outBuf offset:0 atIndex:0];
    [enc setBuffer:modeBuf offset:0 atIndex:1];
    [enc dispatchThreadgroups:grid threadsPerThreadgroup:group];
    [enc endEncoding];
    [cb commit];
    [cb waitUntilCompleted];

    const uint32_t *words = (const uint32_t *)outBuf.contents;
    uint32_t static_or = 0;
    for (int i = 0; i < 64; i++) static_or |= words[i];

    /* Static case 2: write_mask=1 writes even lanes only -> odd lanes must read 0,
     * even lanes must preserve kernel writes (zero-init prologue runs before body). */
    *(uint32_t *)modeBuf.contents = 1u;
    memset(outBuf.contents, 0xCC, 64 * sizeof(uint32_t));
    cb = [q commandBuffer];
    enc = [cb computeCommandEncoder];
    [enc setComputePipelineState:pStatic];
    [enc setBuffer:poisonBuf offset:0 atIndex:0];
    [enc dispatchThreadgroups:grid threadsPerThreadgroup:group];
    [enc setComputePipelineState:cStatic];
    [enc setBuffer:outBuf offset:0 atIndex:0];
    [enc setBuffer:modeBuf offset:0 atIndex:1];
    [enc dispatchThreadgroups:grid threadsPerThreadgroup:group];
    [enc endEncoding];
    [cb commit];
    [cb waitUntilCompleted];

    uint32_t partial_bad = 0;
    for (uint32_t i = 0; i < 64; i++) {
        uint32_t expect = (i & 1u) == 0 ? (0x11111111u ^ i) : 0u;
        if (words[i] != expect) partial_bad++;
    }

    memset(outBuf.contents, 0xCC, 64 * sizeof(uint32_t));
    cb = [q commandBuffer];
    enc = [cb computeCommandEncoder];
    [enc setComputePipelineState:pDyn];
    [enc setBuffer:poisonBuf offset:0 atIndex:0];
    [enc setThreadgroupMemoryLength:64 * sizeof(uint32_t) atIndex:0];
    [enc dispatchThreadgroups:grid threadsPerThreadgroup:group];
    [enc setComputePipelineState:cDyn];
    [enc setBuffer:outBuf offset:0 atIndex:0];
    [enc setThreadgroupMemoryLength:64 * sizeof(uint32_t) atIndex:0];
    [enc dispatchThreadgroups:grid threadsPerThreadgroup:group];
    [enc endEncoding];
    [cb commit];
    [cb waitUntilCompleted];

    uint32_t dyn_or = 0;
    for (int i = 0; i < 64; i++) dyn_or |= words[i];

    if (static_or != 0 || partial_bad != 0 || dyn_or != 0) {
        printf("FAIL threadgroup-zero: tg_len=%lu static_or=0x%08x partial_bad=%u dyn_or=0x%08x\n",
               (unsigned long)cStatic.staticThreadgroupMemoryLength,
               static_or, partial_bad, dyn_or);
        return 1;
    }
    printf("PASS threadgroup-zero: tg_len=%lu static=0 partial=0 dyn=0\n",
           (unsigned long)cStatic.staticThreadgroupMemoryLength);
    return 0;
}

static int
test_fbfetch_dontcare(id<MTLDevice> dev, id<MTLCommandQueue> q, id<MTLLibrary> lib)
{
    id<MTLTexture> tex = make_tex(dev, MTLPixelFormatBGRA8Unorm, 64, 64, 1,
                                  MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead);
    uint8_t seed[64 * 64 * 4];
    for (size_t i = 0; i < sizeof(seed); i += 4) {
        seed[i + 0] = 0xEF; seed[i + 1] = 0xBE; seed[i + 2] = 0xAD; seed[i + 3] = 0xDE;
    }
    [tex replaceRegion:MTLRegionMake2D(0, 0, 64, 64) mipmapLevel:0 withBytes:seed bytesPerRow:64 * 4];

    id<MTLRenderPipelineState> leftPso =
        make_render_pso(dev, lib, @"tri_left_half", @"frag_const",
                        MTLPixelFormatBGRA8Unorm, 1, MTLPixelFormatInvalid, MTLPixelFormatInvalid);
    id<MTLRenderPipelineState> fetchPso =
        make_render_pso(dev, lib, @"tri_full", @"frag_fbfetch_add_blue",
                        MTLPixelFormatBGRA8Unorm, 1, MTLPixelFormatInvalid, MTLPixelFormatInvalid);
    if (!leftPso || !fetchPso) {
        printf("FAIL fbfetch-dontcare: pipeline build failed\n");
        return 1;
    }

    MTLRenderPassDescriptor *rp = [MTLRenderPassDescriptor renderPassDescriptor];
    rp.colorAttachments[0].texture = tex;
    rp.colorAttachments[0].loadAction = MTLLoadActionDontCare;
    rp.colorAttachments[0].storeAction = MTLStoreActionStore;

    float green[4] = { 0.0f, 1.0f, 0.0f, 1.0f };
    id<MTLCommandBuffer> cb = [q commandBuffer];
    id<MTLRenderCommandEncoder> enc = [cb renderCommandEncoderWithDescriptor:rp];
    [enc setRenderPipelineState:leftPso];
    [enc setFragmentBytes:green length:sizeof(green) atIndex:0];
    [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:6];
    [enc setRenderPipelineState:fetchPso];
    [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [enc endEncoding];
    [cb commit];
    [cb waitUntilCompleted];

    uint8_t px[64 * 64 * 4] = { 0 };
    [tex getBytes:px bytesPerRow:64 * 4 fromRegion:MTLRegionMake2D(0, 0, 64, 64) mipmapLevel:0];
    /* Left pixel (16, 32): BGRA = (~64, 255, 0, 255); Right pixel (48, 32): BGRA = (~64, 0, 0, 255) */
    const uint8_t *L = &px[(32 * 64 + 16) * 4];
    const uint8_t *R = &px[(32 * 64 + 48) * 4];
    bool ok = (L[1] >= 250 && L[2] <= 5 && abs((int)L[0] - 64) <= 6) &&
              (R[1] <= 5 && R[2] <= 5 && abs((int)R[0] - 64) <= 6);
    if (!ok) {
        printf("FAIL fbfetch-dontcare: L=(%u,%u,%u,%u) R=(%u,%u,%u,%u)\n",
               L[0], L[1], L[2], L[3], R[0], R[1], R[2], R[3]);
        return 1;
    }
    printf("PASS fbfetch-dontcare: L=(%u,%u,%u,%u) R=(%u,%u,%u,%u)\n",
           L[0], L[1], L[2], L[3], R[0], R[1], R[2], R[3]);
    return 0;
}

static int
test_scissor_load_store(id<MTLDevice> dev, id<MTLCommandQueue> q, id<MTLLibrary> lib)
{
    id<MTLTexture> tex = make_tex(dev, MTLPixelFormatBGRA8Unorm, 256, 256, 1,
                                  MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead);
    uint8_t blue[256 * 256 * 4];
    for (size_t i = 0; i < sizeof(blue); i += 4) {
        blue[i + 0] = 255; blue[i + 1] = 0; blue[i + 2] = 0; blue[i + 3] = 255;
    }
    [tex replaceRegion:MTLRegionMake2D(0, 0, 256, 256) mipmapLevel:0 withBytes:blue bytesPerRow:256 * 4];

    id<MTLRenderPipelineState> pso =
        make_render_pso(dev, lib, @"tri_full", @"frag_const",
                        MTLPixelFormatBGRA8Unorm, 1, MTLPixelFormatInvalid, MTLPixelFormatInvalid);
    if (!pso) {
        printf("FAIL scissor-load-store: pipeline build failed\n");
        return 1;
    }
    MTLRenderPassDescriptor *rp = [MTLRenderPassDescriptor renderPassDescriptor];
    rp.colorAttachments[0].texture = tex;
    rp.colorAttachments[0].loadAction = MTLLoadActionLoad;
    rp.colorAttachments[0].storeAction = MTLStoreActionStore;

    float red[4] = { 1.0f, 0.0f, 0.0f, 1.0f };
    id<MTLCommandBuffer> cb = [q commandBuffer];
    id<MTLRenderCommandEncoder> enc = [cb renderCommandEncoderWithDescriptor:rp];
    [enc setRenderPipelineState:pso];
    [enc setScissorRect:(MTLScissorRect){ 96, 96, 32, 32 }];
    [enc setFragmentBytes:red length:sizeof(red) atIndex:0];
    [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [enc endEncoding];
    [cb commit];
    [cb waitUntilCompleted];

    uint8_t px[256 * 256 * 4] = { 0 };
    [tex getBytes:px bytesPerRow:256 * 4 fromRegion:MTLRegionMake2D(0, 0, 256, 256) mipmapLevel:0];
    const uint8_t *inP = &px[(112 * 256 + 112) * 4];
    const uint8_t *outP = &px[(16 * 256 + 16) * 4];
    bool ok = (inP[2] >= 250 && inP[0] <= 5) && (outP[0] >= 250 && outP[2] <= 5);
    if (!ok) {
        printf("FAIL scissor-load-store: in=(%u,%u,%u,%u) out=(%u,%u,%u,%u)\n",
               inP[0], inP[1], inP[2], inP[3], outP[0], outP[1], outP[2], outP[3]);
        return 1;
    }
    printf("PASS scissor-load-store: in=(%u,%u,%u,%u) out=(%u,%u,%u,%u)\n",
           inP[0], inP[1], inP[2], inP[3], outP[0], outP[1], outP[2], outP[3]);
    return 0;
}

static int
test_separate_depth_stencil(id<MTLDevice> dev, id<MTLCommandQueue> q, id<MTLLibrary> lib)
{
    id<MTLTexture> color = make_tex(dev, MTLPixelFormatBGRA8Unorm, 64, 64, 1,
                                    MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead);
    id<MTLTexture> depth = make_tex(dev, MTLPixelFormatDepth32Float, 64, 64, 1,
                                    MTLTextureUsageRenderTarget);
    id<MTLTexture> stencil = make_tex(dev, MTLPixelFormatStencil8, 64, 64, 1,
                                      MTLTextureUsageRenderTarget);
    id<MTLRenderPipelineState> pso =
        make_render_pso(dev, lib, @"tri_full", @"frag_const",
                        MTLPixelFormatBGRA8Unorm, 1,
                        MTLPixelFormatDepth32Float, MTLPixelFormatStencil8);
    if (!color || !depth || !stencil || !pso) {
        printf("FAIL separate-depth-stencil: setup failed\n");
        return 1;
    }

    /* Pass 1: clear separate Stencil8 to 0x5A and store it. */
    MTLRenderPassDescriptor *rp1 = [MTLRenderPassDescriptor renderPassDescriptor];
    rp1.colorAttachments[0].texture = color;
    rp1.colorAttachments[0].loadAction = MTLLoadActionClear;
    rp1.colorAttachments[0].clearColor = MTLClearColorMake(0, 0, 0, 1);
    rp1.colorAttachments[0].storeAction = MTLStoreActionStore;
    rp1.depthAttachment.texture = depth;
    rp1.depthAttachment.loadAction = MTLLoadActionClear;
    rp1.depthAttachment.clearDepth = 1.0;
    rp1.depthAttachment.storeAction = MTLStoreActionStore;
    rp1.stencilAttachment.texture = stencil;
    rp1.stencilAttachment.loadAction = MTLLoadActionClear;
    rp1.stencilAttachment.clearStencil = 0x5A;
    rp1.stencilAttachment.storeAction = MTLStoreActionStore;

    id<MTLCommandBuffer> cb1 = [q commandBuffer];
    id<MTLRenderCommandEncoder> enc1 = [cb1 renderCommandEncoderWithDescriptor:rp1];
    [enc1 endEncoding];
    [cb1 commit];
    [cb1 waitUntilCompleted];

    /* Pass 2: use a fresh Depth32Float with the stored Stencil8 (MTLLoadActionLoad),
     * test stencil == 0x5A, and paint green only if stencil survived across passes. */
    id<MTLTexture> depth2 = make_tex(dev, MTLPixelFormatDepth32Float, 64, 64, 1,
                                     MTLTextureUsageRenderTarget);
    MTLDepthStencilDescriptor *dsd = [[MTLDepthStencilDescriptor alloc] init];
    dsd.frontFaceStencil.stencilCompareFunction = MTLCompareFunctionEqual;
    dsd.frontFaceStencil.readMask = 0xFF;
    dsd.frontFaceStencil.writeMask = 0x00;
    dsd.backFaceStencil = dsd.frontFaceStencil;
    id<MTLDepthStencilState> dss = [dev newDepthStencilStateWithDescriptor:dsd];

    MTLRenderPassDescriptor *rp2 = [MTLRenderPassDescriptor renderPassDescriptor];
    rp2.colorAttachments[0].texture = color;
    rp2.colorAttachments[0].loadAction = MTLLoadActionClear;
    rp2.colorAttachments[0].clearColor = MTLClearColorMake(1, 0, 0, 1);
    rp2.colorAttachments[0].storeAction = MTLStoreActionStore;
    rp2.depthAttachment.texture = depth2;
    rp2.depthAttachment.loadAction = MTLLoadActionClear;
    rp2.depthAttachment.clearDepth = 1.0;
    rp2.depthAttachment.storeAction = MTLStoreActionDontCare;
    rp2.stencilAttachment.texture = stencil;
    rp2.stencilAttachment.loadAction = MTLLoadActionLoad;
    rp2.stencilAttachment.storeAction = MTLStoreActionDontCare;

    float green[4] = { 0.0f, 1.0f, 0.0f, 1.0f };
    id<MTLCommandBuffer> cb2 = [q commandBuffer];
    id<MTLRenderCommandEncoder> enc2 = [cb2 renderCommandEncoderWithDescriptor:rp2];
    [enc2 setRenderPipelineState:pso];
    [enc2 setDepthStencilState:dss];
    [enc2 setStencilReferenceValue:0x5A];
    [enc2 setFragmentBytes:green length:sizeof(green) atIndex:0];
    [enc2 drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [enc2 endEncoding];
    [cb2 commit];
    [cb2 waitUntilCompleted];

    uint8_t px[4] = { 0 };
    [color getBytes:px bytesPerRow:64 * 4 fromRegion:MTLRegionMake2D(32, 32, 1, 1) mipmapLevel:0];
    if (px[1] < 250 || px[2] > 5) {
        printf("FAIL separate-depth-stencil: px=(%u,%u,%u,%u)\n", px[0], px[1], px[2], px[3]);
        return 1;
    }
    printf("PASS separate-depth-stencil: px=(%u,%u,%u,%u)\n", px[0], px[1], px[2], px[3]);
    return 0;
}

static int
test_late_msaa_resolve(id<MTLDevice> dev, id<MTLCommandQueue> q, id<MTLLibrary> lib)
{
    id<MTLTexture> msaa = make_tex(dev, MTLPixelFormatRGBA8Unorm, 64, 64, 4,
                                   MTLTextureUsageRenderTarget);
    id<MTLTexture> resolved = make_tex(dev, MTLPixelFormatBGRA8Unorm, 64, 64, 1,
                                       MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead);
    id<MTLRenderPipelineState> pso =
        make_render_pso(dev, lib, @"tri_top_half", @"frag_const",
                        MTLPixelFormatRGBA8Unorm, 4, MTLPixelFormatInvalid, MTLPixelFormatInvalid);
    if (!msaa || !resolved || !pso) {
        printf("FAIL late-msaa-resolve: setup failed\n");
        return 1;
    }

    MTLRenderPassDescriptor *rp = [MTLRenderPassDescriptor renderPassDescriptor];
    rp.colorAttachments[0].texture = msaa;
    rp.colorAttachments[0].loadAction = MTLLoadActionClear;
    rp.colorAttachments[0].clearColor = MTLClearColorMake(0, 0, 1, 1);
    rp.colorAttachments[0].storeAction = MTLStoreActionUnknown;

    float red[4] = { 1.0f, 0.0f, 0.0f, 1.0f };
    id<MTLCommandBuffer> cb = [q commandBuffer];
    id<MTLRenderCommandEncoder> enc = [cb renderCommandEncoderWithDescriptor:rp];
    [enc setRenderPipelineState:pso];
    [enc setFragmentBytes:red length:sizeof(red) atIndex:0];
    [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:6];
    id<AnnibaleRenderEncoderResolveSPI> spi = (id<AnnibaleRenderEncoderResolveSPI>)enc;
    if ([spi respondsToSelector:@selector(setColorResolveTexture:slice:depthPlane:level:yInvert:atIndex:)]) {
        [spi setColorResolveTexture:resolved slice:0 depthPlane:0 level:0 yInvert:YES atIndex:0];
    }
    [enc setColorStoreAction:MTLStoreActionMultisampleResolve atIndex:0];
    [enc endEncoding];
    [cb commit];
    [cb waitUntilCompleted];

    uint8_t px[64 * 64 * 4] = { 0 };
    [resolved getBytes:px bytesPerRow:64 * 4 fromRegion:MTLRegionMake2D(0, 0, 64, 64) mipmapLevel:0];
    /* Top-half draw with yInvert:YES lands in bottom half (y=48) as red in BGRA (B=0,G=0,R=255),
     * while top half (y=16) holds clear blue (B=255,G=0,R=0). */
    const uint8_t *topP = &px[(16 * 64 + 32) * 4];
    const uint8_t *botP = &px[(48 * 64 + 32) * 4];
    bool ok = (botP[2] >= 250 && botP[0] <= 5) && (topP[0] >= 250 && topP[2] <= 5);
    if (!ok) {
        printf("FAIL late-msaa-resolve: top=(%u,%u,%u,%u) bot=(%u,%u,%u,%u)\n",
               topP[0], topP[1], topP[2], topP[3], botP[0], botP[1], botP[2], botP[3]);
        return 1;
    }
    printf("PASS late-msaa-resolve: top=(%u,%u,%u,%u) bot=(%u,%u,%u,%u)\n",
           topP[0], topP[1], topP[2], topP[3], botP[0], botP[1], botP[2], botP[3]);
    return 0;
}

static int
test_rotated_srgb_view(id<MTLDevice> dev, id<MTLCommandQueue> q, id<MTLLibrary> lib)
{
    id<MTLTexture> base = make_tex(dev, MTLPixelFormatBGRA8Unorm, 64, 64, 1,
                                   MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead |
                                   MTLTextureUsagePixelFormatView);
    id<MTLTexture> srgb = [base newTextureViewWithPixelFormat:MTLPixelFormatBGRA8Unorm_sRGB];
    id<MTLRenderPipelineState> pso =
        make_render_pso(dev, lib, @"tri_full", @"frag_const",
                        MTLPixelFormatBGRA8Unorm_sRGB, 1,
                        MTLPixelFormatInvalid, MTLPixelFormatInvalid);
    if (!base || !srgb || !pso) {
        printf("FAIL rotated-srgb-view: setup failed\n");
        return 1;
    }
    MTLRenderPassDescriptor *rp = [MTLRenderPassDescriptor renderPassDescriptor];
    rp.colorAttachments[0].texture = srgb;
    rp.colorAttachments[0].loadAction = MTLLoadActionClear;
    rp.colorAttachments[0].clearColor = MTLClearColorMake(0, 0, 0, 1);
    rp.colorAttachments[0].storeAction = MTLStoreActionStore;

    float halfLinear[4] = { 0.5f, 0.5f, 0.5f, 1.0f };
    id<MTLCommandBuffer> cb = [q commandBuffer];
    id<MTLRenderCommandEncoder> enc = [cb renderCommandEncoderWithDescriptor:rp];
    [enc setRenderPipelineState:pso];
    [enc setFragmentBytes:halfLinear length:sizeof(halfLinear) atIndex:0];
    [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [enc endEncoding];
    [cb commit];
    [cb waitUntilCompleted];

    uint8_t px[4] = { 0 };
    [base getBytes:px bytesPerRow:64 * 4 fromRegion:MTLRegionMake2D(32, 32, 1, 1) mipmapLevel:0];
    /* Linear 0.5 in sRGB encodes to ~188 (vs linear 128). */
    bool ok = abs((int)px[0] - 188) <= 8 && abs((int)px[1] - 188) <= 8 && abs((int)px[2] - 188) <= 8;
    if (!ok) {
        printf("FAIL rotated-srgb-view: px=(%u,%u,%u,%u)\n", px[0], px[1], px[2], px[3]);
        return 1;
    }
    printf("PASS rotated-srgb-view: px=(%u,%u,%u,%u)\n", px[0], px[1], px[2], px[3]);
    return 0;
}

int
main(int argc, const char **argv)
{
    @autoreleasepool {
        const char *filter = NULL;
        for (int i = 1; i + 1 < argc; i++) {
            if (strcmp(argv[i], "--test") == 0) filter = argv[i + 1];
        }
        id<MTLDevice> dev = MTLCreateSystemDefaultDevice();
        if (!dev) {
            fprintf(stderr, "FAIL: no Metal device\n");
            return 1;
        }
        id<MTLCommandQueue> q = [dev newCommandQueue];
        NSError *err = nil;
        id<MTLLibrary> lib = [dev newLibraryWithSource:kProbeShaders options:nil error:&err];
        if (!lib) {
            fprintf(stderr, "FAIL: shader compile failed: %s\n",
                    err.localizedDescription.UTF8String);
            return 1;
        }
        struct { const char *name; int (*fn)(id<MTLDevice>, id<MTLCommandQueue>, id<MTLLibrary>); } cases[] = {
            { "threadgroup-zero", test_threadgroup_zero },
            { "fbfetch-dontcare", test_fbfetch_dontcare },
            { "scissor-load-store", test_scissor_load_store },
            { "separate-depth-stencil", test_separate_depth_stencil },
            { "late-msaa-resolve", test_late_msaa_resolve },
            { "rotated-srgb-view", test_rotated_srgb_view },
        };
        int failures = 0;
        int ran = 0;
        for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
            if (filter && strcmp(filter, cases[i].name) != 0) continue;
            ran++;
            failures += cases[i].fn(dev, q, lib);
        }
        if (ran == 0) {
            fprintf(stderr, "FAIL: unknown test filter '%s'\n", filter ? filter : "");
            return 1;
        }
        printf("SUMMARY: %d/%d passed\n", ran - failures, ran);
        return failures ? 1 : 0;
    }
}
