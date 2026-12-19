// SPDX-License-Identifier: BSD-2-Clause-Patent
#import <Metal/Metal.h>
#import <objc/message.h>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include "bridge/NativeMetalObjects.h"

#define NBObject NSObject
struct DetailSpan { DetailSpan(unsigned, uintptr_t) {} };
struct NmbFunction {};
struct NmbComputePipeline { id<MTLComputePipelineState> state; };
struct NmbRenderPipeline { id<MTLRenderPipelineState> state; };
static NmbDevice *gDevice;

@interface NBFunction : NSObject
@property(nonatomic) NmbFunction *handle;
@end
@implementation NBFunction
- (MTLFunctionType)functionType { return MTLFunctionTypeKernel; }
@end

void nmb_compute_pipeline_release(NmbComputePipeline *) {}
void nmb_render_pipeline_release(NmbRenderPipeline *) {}
uint64_t nmb_compute_pipeline_resource_id(const NmbComputePipeline *) { return 0; }
uint64_t nmb_render_pipeline_resource_id(const NmbRenderPipeline *) { return 0; }
bool nmb_device_max_threads_per_threadgroup(const NmbDevice *, uint64_t *) { return false; }
uint64_t nmb_compute_pipeline_max_threads(const NmbComputePipeline *p) { return p->state.maxTotalThreadsPerThreadgroup; }
uint64_t nmb_compute_pipeline_execution_width(const NmbComputePipeline *p) { return p->state.threadExecutionWidth; }
uint64_t nmb_compute_pipeline_static_memory_length(const NmbComputePipeline *p) { return p->state.staticThreadgroupMemoryLength; }
bool nmb_compute_pipeline_required_threads(const NmbComputePipeline *p, uint64_t out[3]) {
    MTLSize s = p->state.requiredThreadsPerThreadgroup;
    out[0] = s.width;
    out[1] = s.height;
    out[2] = s.depth;
    return true;
}
uint64_t nmb_render_pipeline_imageblock_sample_length(const NmbRenderPipeline *p) { return p->state.imageblockSampleLength; }
uint64_t nmb_render_pipeline_imageblock_memory_length(const NmbRenderPipeline *p, const uint64_t dims[3]) {
    return [p->state imageblockMemoryLengthForDimensions:MTLSizeMake(dims[0], dims[1], dims[2])];
}
static NSError *nbError(NSString *message) {
    return [NSError errorWithDomain:@"Metal pipeline fixture" code:1 userInfo:@{NSLocalizedDescriptionKey:message}];
}
#include "pipeline_frontend.inc"

static bool same(MTLSize a, MTLSize b) { return a.width == b.width && a.height == b.height && a.depth == b.depth; }

// Allow the fixture to reach a failing assertion against a checkout with the old C descriptor.
template <typename Descriptor>
static auto shape(const Descriptor &p, int) -> decltype(p.required_threads[0], MTLSize()) {
    return MTLSizeMake(p.required_threads[0], p.required_threads[1], p.required_threads[2]);
}
template <typename Descriptor>
static MTLSize shape(const Descriptor &, long) { return MTLSizeMake(0, 0, 0); }

static int failures;
static void check(bool passed, const char *message) {
    if (!passed) {
        fprintf(stderr, "%s\n", message);
        ++failures;
    }
}

int main() {
    @autoreleasepool {
        id<MTLDevice> device = MTLCreateSystemDefaultDevice();
        if (!device) return 2;
        NSString *source = @"#include <metal_stdlib>\nusing namespace metal;"
            "kernel void k(device uint *out [[buffer(0)]], uint i [[thread_index_in_threadgroup]], "
            "uint n [[threads_per_threadgroup]]) { threadgroup uint mem[64]; mem[i % 64] = i; "
            "threadgroup_barrier(mem_flags::mem_threadgroup); if (!i) *out = mem[(n - 1) % 64] + 1; } "
            "kernel void plain(device uint *out [[buffer(0)]]) { *out = 1; } "
            "vertex float4 v(uint i [[vertex_id]]) { return float4(i,0,0,1); } "
            "fragment float4 f() { return float4(1); }";
        NSError *error = nil;
        id<MTLLibrary> library = [device newLibraryWithSource:source options:nil error:&error];
        if (!library) { fprintf(stderr, "%s\n", error.localizedDescription.UTF8String); return 2; }
        MTLComputePipelineDescriptor *d = [MTLComputePipelineDescriptor new];
        d.computeFunction = [library newFunctionWithName:@"k"];
        d.requiredThreadsPerThreadgroup = MTLSizeMake(8, 1, 1);
        NmbComputePipeline compute{[device newComputePipelineStateWithDescriptor:d options:0 reflection:nullptr error:&error]};
        if (!compute.state) { fprintf(stderr, "%s\n", error.localizedDescription.UTF8String); return 2; }
        NBComputePipeline *wrapper = [NBComputePipeline new];
        wrapper.handle = &compute;
        id<MTLComputePipelineState> cs = (id<MTLComputePipelineState>)wrapper;
        check([cs respondsToSelector:@selector(staticThreadgroupMemoryLength)] && cs.staticThreadgroupMemoryLength == 256,
              "staticThreadgroupMemoryLength must expose the compiled 256-byte allocation");
        check([cs respondsToSelector:@selector(requiredThreadsPerThreadgroup)] &&
              same(cs.requiredThreadsPerThreadgroup, compute.state.requiredThreadsPerThreadgroup) &&
              same(cs.requiredThreadsPerThreadgroup, MTLSizeMake(8, 1, 1)), "pipeline must expose the compiled group shape");
        check(cs.maxTotalThreadsPerThreadgroup == 8, "stock maximum clamps to the 8-thread required group");

        MTLRenderPipelineDescriptor *render = [MTLRenderPipelineDescriptor new];
        render.vertexFunction = [library newFunctionWithName:@"v"];
        render.fragmentFunction = [library newFunctionWithName:@"f"];
        render.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA8Unorm;
        NmbRenderPipeline drawing{[device newRenderPipelineStateWithDescriptor:render error:&error]};
        if (!drawing.state) { fprintf(stderr, "%s\n", error.localizedDescription.UTF8String); return 2; }
        NBRenderPipeline *renderWrapper = [NBRenderPipeline new];
        renderWrapper.handle = &drawing;
        id<MTLRenderPipelineState> rs = (id<MTLRenderPipelineState>)renderWrapper;
        check([rs respondsToSelector:@selector(imageblockSampleLength)] && rs.imageblockSampleLength == 4,
              "imageblockSampleLength must expose the compiled RGBA8 sample size");
        check([rs respondsToSelector:@selector(imageblockMemoryLengthForDimensions:)] &&
              [rs imageblockMemoryLengthForDimensions:MTLSizeMake(16, 16, 1)] == 1024 &&
              [rs imageblockMemoryLengthForDimensions:MTLSizeMake(16, 16, 2)] == 1024 &&
              [rs imageblockMemoryLengthForDimensions:MTLSizeMake(32, 16, 1)] == 2048, "imageblock dimensions must reach the layout query");

        NBFunction *function = [NBFunction new];
        NmbFunction handle;
        function.handle = &handle;
        d.computeFunction = (id<MTLFunction>)function;
        NmbComputePipelineDescriptor forwarded{};
        std::vector<NmbFunction *> linked, privateLinked;
        check(computeDescriptor(d, &forwarded, linked, privateLinked, &error) &&
              same(shape(forwarded, 0), MTLSizeMake(8, 1, 1)), "compute descriptor initialization must forward all axes");
        d.requiredThreadsPerThreadgroup = MTLSizeMake(8, 0, 1);
        check(computeDescriptor(d, &forwarded, linked, privateLinked, &error) &&
              same(shape(forwarded, 0), MTLSizeMake(8, 0, 1)), "partial zero must reach the runtime's creation validator");
        d.requiredThreadsPerThreadgroup = MTLSizeMake((NSUInteger)UINT32_MAX + 1, 1, 1);
        check(!computeDescriptor(d, &forwarded, linked, privateLinked, &error) && error != nil,
              "an unrepresentable axis must be refused before the C ABI conversion");
        d.requiredThreadsPerThreadgroup = MTLSizeMake(0, 0, 0);
        check(computeDescriptor(d, &forwarded, linked, privateLinked, &error) &&
              same(shape(forwarded, 0), MTLSizeMake(0, 0, 0)), "the all-zero shape must stay unset");

        NmbComputePipeline plain{[device newComputePipelineStateWithFunction:[library newFunctionWithName:@"plain"] error:&error]};
        if (!plain.state) return 2;
        wrapper.handle = &plain;
        check([cs respondsToSelector:@selector(staticThreadgroupMemoryLength)] && cs.staticThreadgroupMemoryLength == 0,
              "the compute query must also return zero for an allocation-free kernel");
        wrapper.handle = nullptr;
        renderWrapper.handle = nullptr;
    }
    return failures ? 1 : 0;
}
