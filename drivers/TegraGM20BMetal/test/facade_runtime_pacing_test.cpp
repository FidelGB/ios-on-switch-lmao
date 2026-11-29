// SPDX-License-Identifier: MIT
#include "facade_compute.h"
#include "facade_drawn.h"
#include "bazel/testing/fresh_process.h"

#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace drawn;

long long counterValue(id<MTLDevice> device, NSString *name)
{
    return [harness::counters(device)[name] longLongValue];
}

uint32_t waitAhead(id<MTLCommandBuffer> cb)
{
    return [((NSNumber * (*)(id, SEL)) objc_msgSend)((id)cb, sel_registerName("switchMetalWaitAhead"))
        unsignedIntValue];
}

NSDictionary *pipelinedInfo(id<MTLCommandBuffer> cb)
{
    return ((NSDictionary * (*)(id, SEL)) objc_msgSend)((id)cb, sel_registerName("switchMetalPipelined"));
}

std::string pathOf(id<MTLCommandBuffer> cb)
{
    NSString *p = ((NSString * (*)(id, SEL)) objc_msgSend)((id)cb, sel_registerName("switchMetalPath"));
    return p ? p.UTF8String : "";
}

struct SemGuard {
    dispatch_semaphore_t sem;
    bool released = false;

    void release()
    {
        if (!released) {
            released = true;
            dispatch_semaphore_signal(sem);
        }
    }

    ~SemGuard()
    {
        release();
    }
};

std::vector<gm20b::PackEntry> fragmentTexEntry()
{
    gm20b::PackEntry texture = {};
    texture.offset = 0;
    texture.kind = gm20b::EntryTexture;
    texture.stage = 2;
    texture.slot = 0;
    texture.samplerKind = gm20b::SamplerSlot;
    texture.sampler = 0;
    return {texture};
}

id<MTLTexture> makeTexture(id<MTLDevice> device, NSUInteger width, NSUInteger height, bool mipmapped,
                           MTLTextureUsage usage)
{
    MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm
                                                                                 width:width
                                                                                height:height
                                                                             mipmapped:mipmapped];
    d.storageMode = MTLStorageModePrivate;
    d.usage = usage;
    return [device newTextureWithDescriptor:d];
}

id<MTLTexture> makeRotatedSurfaceTexture(id<MTLDevice> device)
{
    IOSurfaceRef surface = IOSurfaceCreate((__bridge CFDictionaryRef) @{
        (id)kIOSurfaceWidth : @32,
        (id)kIOSurfaceHeight : @64,
        (id)kIOSurfaceBytesPerElement : @4,
        (id)kIOSurfaceBytesPerRow : @128,
        (id)kIOSurfaceAllocSize : @(64 * 128),
        (id)kIOSurfacePixelFormat : @(uint32_t('BGRA'))
    });
    if (!surface)
        return nil;
    MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm
                                                                                 width:64
                                                                                height:32
                                                                             mipmapped:NO];
    d.storageMode = MTLStorageModeShared;
    d.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
    [d setValue:@1 forKey:@"rotation"];
    id<MTLTexture> t = [device newTextureWithDescriptor:d iosurface:surface plane:0];
    CFRelease(surface);
    return t;
}

void drawPass(id<MTLCommandBuffer> cb, id<MTLTexture> target, id<MTLRenderPipelineState> state,
              MTLLoadAction load, NSUInteger level = 0, NSUInteger slice = 0, id<MTLTexture> sampled = nil,
              id<MTLSamplerState> sampler = nil, int draws = 1)
{
    MTLRenderPassDescriptor *p = [MTLRenderPassDescriptor renderPassDescriptor];
    p.colorAttachments[0].texture = target;
    p.colorAttachments[0].level = level;
    p.colorAttachments[0].slice = slice;
    p.colorAttachments[0].loadAction = load;
    p.colorAttachments[0].storeAction = MTLStoreActionStore;
    id<MTLRenderCommandEncoder> e = [cb renderCommandEncoderWithDescriptor:p];
    [e setRenderPipelineState:state];
    [e setVertexBytes:kTriangle length:sizeof kTriangle atIndex:0];
    if (sampled)
        [e setFragmentTexture:sampled atIndex:0];
    if (sampler)
        [e setFragmentSamplerState:sampler atIndex:0];
    for (int i = 0; i < draws; ++i)
        [e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [e endEncoding];
}

void passReadFastHitsMipLevelAndRotatedTargets()
{
    const Opened o = openPacked(false);
    ASSERT_TRUE(o.device != nil && o.state != nil) << o.why;
    id<MTLCommandQueue> queue = [o.device newCommandQueue];
    id<MTLTexture> mipTex = makeTexture(o.device, 64, 64, true, MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead);
    id<MTLTexture> rotTex = makeRotatedSurfaceTexture(o.device);
    ASSERT_TRUE(mipTex != nil && rotTex != nil);
    ASSERT_GT(mipTex.mipmapLevelCount, 2u);

    MTLTextureDescriptor *arrDesc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm
                                                                                       width:32
                                                                                      height:32
                                                                                   mipmapped:NO];
    arrDesc.textureType = MTLTextureType2DArray;
    arrDesc.arrayLength = 2;
    arrDesc.storageMode = MTLStorageModePrivate;
    arrDesc.usage = MTLTextureUsageRenderTarget;
    id<MTLTexture> arrayTex = [o.device newTextureWithDescriptor:arrDesc];
    ASSERT_NE(arrayTex, nil);

    ASSERT_GE(jobsOfDrawn(queue, mipTex, o.state, nil), 1u);

    const auto hits = [] {
#if !defined(SWITCH_DEBUG) || SWITCH_DEBUG
        return gm20b::frameCpuCounts().passes[size_t(gm20b::PassOpen::Hit)].load(std::memory_order_relaxed);
#else
        return uint64_t(0);
#endif
    };

    const auto runAndCheck = [&](id<MTLTexture> tex, NSUInteger level, NSUInteger slice, bool expectHit) {
        const uint64_t hitsBefore = hits();
        id<MTLCommandBuffer> cb = [queue commandBuffer];
        drawPass(cb, tex, o.state, MTLLoadActionClear, level, slice);
        [cb commit];
        [cb waitUntilCompleted];
        ASSERT_EQ(cb.status, MTLCommandBufferStatusCompleted) << text(cb.error);
        EXPECT_EQ(pathOf(cb), "gm20b");
#if !defined(SWITCH_DEBUG) || SWITCH_DEBUG
        if (expectHit)
            EXPECT_EQ(hits() - hitsBefore, 1u);
        else
            EXPECT_EQ(hits() - hitsBefore, 0u);
#else
        (void)expectHit;
#endif
    };

    runAndCheck(mipTex, 2, 0, true);
    runAndCheck(rotTex, 0, 0, true);
    runAndCheck(arrayTex, 0, 1, false);
}

void directCommitFusesConsecutiveLoadPassesAndStopsOnTargetSample()
{
    const std::string metallib = writeMetallib();
    const std::string pack =
        writePack(packKey(kPacked), {}, {}, true, "", {}, fragmentTexEntry());
    NSString *why = nil;
    id<MTLDevice> device = open(pack, &why);
    ASSERT_NE(device, nil) << (why.UTF8String ?: "?");
    metal_complete_states(dir().c_str());
    NSError *error = nil;
    id<MTLLibrary> library = [device newLibraryWithURL:[NSURL fileURLWithPath:@(metallib.c_str())] error:&error];
    ASSERT_NE(library, nil) << text(error);
    id<MTLRenderPipelineState> state = [device newRenderPipelineStateWithDescriptor:descriptor(library, kPacked)
                                                                              error:&error];
    ASSERT_NE(state, nil) << text(error);
    id<MTLCommandQueue> queue = [device newCommandQueue];
    id<MTLTexture> target = makeTexture(device, 64, 64, false, MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead);
    id<MTLTexture> source = makeTexture(device, 64, 64, false, MTLTextureUsageShaderRead);
    id<MTLSamplerState> sampler = [device newSamplerStateWithDescriptor:[MTLSamplerDescriptor new]];
    ASSERT_TRUE(target != nil && source != nil && sampler != nil);

    {
        id<MTLCommandBuffer> warm = [queue commandBuffer];
        drawPass(warm, target, state, MTLLoadActionClear, 0, 0, source, sampler);
        [warm commit];
        [warm waitUntilCompleted];
        ASSERT_EQ(warm.status, MTLCommandBufferStatusCompleted) << text(warm.error);
        SwitchMetalQueue *rawQueue = (SwitchMetalQueue *)queue;
        for (int i = 0; i < 200 && rawQueue->_queuedOnSubmit.load(std::memory_order_acquire) != 0; ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        ASSERT_EQ(rawQueue->_queuedOnSubmit.load(std::memory_order_acquire), 0u);
    }

    const auto jobCount = [] {
        std::lock_guard<std::mutex> l(kernel_model::callLock);
        return kernel_model::model.jobs.size();
    };

    {
        const size_t jobsBefore = jobCount();
        const long long fusedBefore = counterValue(device, @"fused_passes");
#if SWITCH_METAL_DIAGNOSTICS
        const uint64_t deferredBefore = gRM->stats.deferred.load(std::memory_order_relaxed);
#endif
        id<MTLCommandBuffer> cb = [queue commandBuffer];
        drawPass(cb, target, state, MTLLoadActionClear, 0, 0, source, sampler);
        for (int i = 0; i < 3; ++i)
            drawPass(cb, target, state, MTLLoadActionLoad, 0, 0, source, sampler);
        [cb commit];
        [cb waitUntilCompleted];
        ASSERT_EQ(cb.status, MTLCommandBufferStatusCompleted) << text(cb.error);
        EXPECT_EQ(pathOf(cb), "gm20b");
        EXPECT_EQ(jobCount() - jobsBefore, 1u);
#if SWITCH_METAL_DIAGNOSTICS
        EXPECT_EQ(gRM->stats.deferred.load(std::memory_order_relaxed), deferredBefore)
            << "4-pass load chain must stay on direct commit";
        EXPECT_EQ(counterValue(device, @"fused_passes") - fusedBefore, 3);
#endif
    }

    {
        const long long fusedBefore = counterValue(device, @"fused_passes");
#if SWITCH_METAL_DIAGNOSTICS
        const uint64_t deferredBefore = gRM->stats.deferred.load(std::memory_order_relaxed);
#endif
        id<MTLCommandBuffer> cb = [queue commandBuffer];
        drawPass(cb, target, state, MTLLoadActionClear, 0, 0, source, sampler);
        drawPass(cb, target, state, MTLLoadActionLoad, 0, 0, target, sampler);
        [cb commit];
        [cb waitUntilCompleted];
        ASSERT_EQ(cb.status, MTLCommandBufferStatusCompleted) << text(cb.error);
        EXPECT_EQ(pathOf(cb), "gm20b");
#if SWITCH_METAL_DIAGNOSTICS
        EXPECT_EQ(gRM->stats.deferred.load(std::memory_order_relaxed), deferredBefore);
        EXPECT_EQ(counterValue(device, @"fused_passes") - fusedBefore, 0)
            << "direct fusion must stop when the following pass samples the render target";
#endif
    }
}

void encodeAheadFusesClosedPasses()
{
    const Opened o = openPacked(false);
    ASSERT_TRUE(o.device != nil && o.state != nil) << o.why;
    id<MTLCommandQueue> queue = [o.device newCommandQueue];
    id<MTLTexture> t0 = makeTexture(o.device, 64, 64, false, MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead);
    id<MTLTexture> t1 = makeTexture(o.device, 64, 64, false, MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead);
    ASSERT_TRUE(t0 != nil && t1 != nil);
    ASSERT_GE(jobsOfDrawn(queue, t0, o.state, nil), 1u);

    const long long fusedBefore = counterValue(o.device, @"fused_passes");
    id<MTLCommandBuffer> cb = [queue commandBuffer];
    // 6 consecutive passes on t0 (1 clear + 5 load) then 2 trailing passes on t1 so passes 0..5 are closed and
    // encoded ahead of commit while still seeing their successors inside ended_.
    drawPass(cb, t0, o.state, MTLLoadActionClear, 0, 0, nil, nil, 4);
    for (int i = 0; i < 5; ++i)
        drawPass(cb, t0, o.state, MTLLoadActionLoad, 0, 0, nil, nil, 4);
    drawPass(cb, t1, o.state, MTLLoadActionClear, 0, 0, nil, nil, 2);
    drawPass(cb, t1, o.state, MTLLoadActionLoad, 0, 0, nil, nil, 2);

    const uint32_t waited = waitAhead(cb);
    [cb commit];
    [cb waitUntilCompleted];
    ASSERT_EQ(cb.status, MTLCommandBufferStatusCompleted) << text(cb.error);
    EXPECT_EQ(waited, 0u);
    NSDictionary *p = pipelinedInfo(cb);
    EXPECT_EQ([p[@"given_back"] unsignedIntValue], 0u);
    EXPECT_GE([p[@"pipelined"] intValue], 5);
#if SWITCH_METAL_DIAGNOSTICS
    EXPECT_GE(counterValue(o.device, @"fused_passes") - fusedBefore, 4);
#else
    (void)fusedBefore;
#endif
}

void packReadyComputeEncodesAheadAndEarlySchedules()
{
    const uint32_t maxThreads = uint32_t([MTLComputePipelineDescriptor new].maxTotalThreadsPerThreadgroup);
    const std::string metallib = writeMetallib();
    const std::string pack = writePack(packKey(kPacked), {kernelRecord(0, maxThreads)}, {kernelFacts(0, maxThreads)});
    metal_prepare(pack.c_str(), 0);
    NSString *why = nil;
    id<MTLDevice> device = open(pack, &why);
    ASSERT_NE(device, nil) << (why.UTF8String ?: "?");
    metal_complete_states(dir().c_str());
    NSError *error = nil;
    id<MTLLibrary> renderLib = [device newLibraryWithURL:[NSURL fileURLWithPath:@(metallib.c_str())] error:&error];
    ASSERT_NE(renderLib, nil) << text(error);
    id<MTLRenderPipelineState> renderState = [device newRenderPipelineStateWithDescriptor:descriptor(renderLib, kPacked)
                                                                                    error:&error];
    ASSERT_NE(renderState, nil) << text(error);

    const std::string computeBytes = kernelLibrary();
    dispatch_data_t data =
        dispatch_data_create(computeBytes.data(), computeBytes.size(), nullptr, DISPATCH_DATA_DESTRUCTOR_DEFAULT);
    id<MTLLibrary> computeLib = [device newLibraryWithData:data error:&error];
    ASSERT_NE(computeLib, nil) << text(error);
    MTLComputePipelineDescriptor *cd = [MTLComputePipelineDescriptor new];
    cd.computeFunction = [computeLib newFunctionWithName:@(kernelName(0).c_str())];
    id<MTLComputePipelineState> computeState = [device newComputePipelineStateWithDescriptor:cd
                                                                                     options:MTLPipelineOptionNone
                                                                                  reflection:nil
                                                                                       error:&error];
    ASSERT_NE(computeState, nil) << text(error);

    id<MTLCommandQueue> queue = [device newCommandQueue];
    id<MTLCommandQueue> otherQueue = [device newCommandQueue];
    id<MTLTexture> target = surfaceTarget(device);
    id<MTLTexture> scratch = makeTexture(device, 64, 64, false, MTLTextureUsageRenderTarget);
    id<MTLBuffer> buf = [device newBufferWithLength:256 options:MTLResourceStorageModeShared];
    ASSERT_TRUE(target != nil && scratch != nil && buf != nil);

    {
        id<MTLCommandBuffer> warm = [queue commandBuffer];
        drawPass(warm, scratch, renderState, MTLLoadActionClear);
        id<MTLComputeCommandEncoder> ce = [warm computeCommandEncoder];
        [ce setComputePipelineState:computeState];
        [ce setBuffer:buf offset:0 atIndex:0];
        [ce dispatchThreadgroups:MTLSizeMake(1, 1, 1) threadsPerThreadgroup:MTLSizeMake(1, 1, 1)];
        [ce endEncoding];
        [warm commit];
        [warm waitUntilCompleted];
        ASSERT_EQ(warm.status, MTLCommandBufferStatusCompleted) << text(warm.error);
    }

    {
        id<MTLCommandBuffer> cb = [queue commandBuffer];
        for (int i = 0; i < 6; ++i)
            drawPass(cb, scratch, renderState, i ? MTLLoadActionLoad : MTLLoadActionClear, 0, 0, nil, nil, 4);
        id<MTLComputeCommandEncoder> ce = [cb computeCommandEncoder];
        [ce setComputePipelineState:computeState];
        [ce setBuffer:buf offset:0 atIndex:0];
        [ce dispatchThreadgroups:MTLSizeMake(1, 1, 1) threadsPerThreadgroup:MTLSizeMake(1, 1, 1)];
        [ce endEncoding];
        drawPass(cb, scratch, renderState, MTLLoadActionLoad, 0, 0, nil, nil, 4);
        drawPass(cb, scratch, renderState, MTLLoadActionLoad, 0, 0, nil, nil, 4);

        const uint32_t waited = waitAhead(cb);
        [cb commit];
        [cb waitUntilCompleted];
        ASSERT_EQ(cb.status, MTLCommandBufferStatusCompleted) << text(cb.error);
        EXPECT_EQ(waited, 0u);
        NSDictionary *p = pipelinedInfo(cb);
        EXPECT_EQ([p[@"stopped"] unsignedIntValue], 0u);
        EXPECT_EQ([p[@"given_back"] unsignedIntValue], 0u);
        EXPECT_GE([p[@"pipelined"] intValue], 7) << "encodeAhead must advance past pack-ready OpCompute";
    }

    {
        id<MTLCommandBuffer> cb = [queue commandBuffer];
        for (int i = 0; i < 4; ++i)
            drawPass(cb, target, renderState, i ? MTLLoadActionLoad : MTLLoadActionClear, 0, 0, nil, nil, 4);
        id<MTLComputeCommandEncoder> ce = [cb computeCommandEncoder];
        [ce setComputePipelineState:computeState];
        [ce setBuffer:buf offset:0 atIndex:0];
        [ce dispatchThreadgroups:MTLSizeMake(1, 1, 1) threadsPerThreadgroup:MTLSizeMake(1, 1, 1)];
        [ce endEncoding];
        drawPass(cb, target, renderState, MTLLoadActionLoad, 0, 0, nil, nil, 4);

        id<MTLCommandBuffer> blocker = [otherQueue commandBuffer];
        drawPass(blocker, scratch, renderState, MTLLoadActionClear);

        kernel_model::Model &m = kernel_model::model;
        dispatch_semaphore_t inBlock = dispatch_semaphore_create(0);
        dispatch_semaphore_t releaseBlock = dispatch_semaphore_create(0);
        dispatch_semaphore_t inJob = dispatch_semaphore_create(0);
        dispatch_semaphore_t releaseJob = dispatch_semaphore_create(0);
        std::atomic<int> jobNo{0};
        const kernel_model::HooksCleared cleared;
        SemGuard blockGuard{releaseBlock};
        SemGuard jobGuard{releaseJob};
        size_t promisesBefore = 0;
        {
            std::lock_guard<std::mutex> l(kernel_model::callLock);
            promisesBefore = m.promiseCalls.size();
            m.jobAdded = [&m, &jobNo, inBlock, releaseBlock, inJob, releaseJob] {
                const auto &j = m.jobs.back();
                __atomic_store_n(&m.fence(j.channel - 1).completed, j.seqno, __ATOMIC_RELEASE);
                const int n = jobNo.fetch_add(1, std::memory_order_acq_rel) + 1;
                if (n == 1) {
                    dispatch_semaphore_signal(inBlock);
                    dispatch_semaphore_wait(releaseBlock, DISPATCH_TIME_FOREVER);
                } else if (n == 2) {
                    dispatch_semaphore_signal(inJob);
                    dispatch_semaphore_wait(releaseJob, DISPATCH_TIME_FOREVER);
                }
            };
        }

        [blocker commit];
        ASSERT_FALSE(dispatch_semaphore_wait(inBlock, dispatch_time(DISPATCH_TIME_NOW, 10 * int64_t(NSEC_PER_SEC))));
        [cb commit];
        blockGuard.release();
        ASSERT_FALSE(dispatch_semaphore_wait(inJob, dispatch_time(DISPATCH_TIME_NOW, 10 * int64_t(NSEC_PER_SEC))));

        dispatch_semaphore_t scheduledDone = dispatch_semaphore_create(0);
        std::thread waiter([cb, scheduledDone] {
            [cb waitUntilScheduled];
            dispatch_semaphore_signal(scheduledDone);
        });
        const bool early =
            dispatch_semaphore_wait(scheduledDone, dispatch_time(DISPATCH_TIME_NOW, 2 * int64_t(NSEC_PER_SEC))) == 0;
        EXPECT_TRUE(early) << "RenderServer CB with pack-ready OpCompute must early-schedule";
        jobGuard.release();
        waiter.join();
        [blocker waitUntilCompleted];
        [cb waitUntilCompleted];
        ASSERT_EQ(cb.status, MTLCommandBufferStatusCompleted) << text(cb.error);

        std::lock_guard<std::mutex> l(kernel_model::callLock);
        ASSERT_EQ(m.promiseCalls.size(), promisesBefore + 1u);
        EXPECT_EQ(m.promiseCalls.back().op, uint32_t(TegraGM20BPromiseMake));
    }
}

void renderServerLargeCommandBufferSplitsBeyondThreeRanges()
{
    const Opened o = openPacked(true);
    ASSERT_TRUE(o.device != nil && o.state != nil) << o.why;
    id<MTLCommandQueue> queue = [o.device newCommandQueue];
    id<MTLCommandQueue> otherQueue = [o.device newCommandQueue];
    std::vector<id<MTLTexture>> targets;
    for (int i = 0; i < 4; ++i) {
        id<MTLTexture> t = makeTexture(o.device, 64, 64, false, MTLTextureUsageRenderTarget);
        ASSERT_NE(t, nil);
        targets.push_back(t);
    }
    ASSERT_GE(jobsOfDrawn(queue, targets[0], o.state, nil), 1u);

    // Hold gm20b.submit briefly so the 48-pass RenderServer CB reaches splitCommittedRange as one committed segment.
    kernel_model::Model &m = kernel_model::model;
    dispatch_semaphore_t inBlock = dispatch_semaphore_create(0);
    dispatch_semaphore_t releaseBlock = dispatch_semaphore_create(0);
    std::atomic<int> jobNo{0};
    const kernel_model::HooksCleared cleared;
    SemGuard blockGuard{releaseBlock};
    size_t jobsBefore = 0;
    {
        std::lock_guard<std::mutex> l(kernel_model::callLock);
        jobsBefore = m.jobs.size();
        m.jobAdded = [&m, &jobNo, inBlock, releaseBlock] {
            const auto &j = m.jobs.back();
            __atomic_store_n(&m.fence(j.channel - 1).completed, j.seqno, __ATOMIC_RELEASE);
            if (jobNo.fetch_add(1, std::memory_order_acq_rel) == 0) {
                dispatch_semaphore_signal(inBlock);
                dispatch_semaphore_wait(releaseBlock, DISPATCH_TIME_FOREVER);
            }
        };
    }

    id<MTLCommandBuffer> blocker = [otherQueue commandBuffer];
    drawPass(blocker, targets[0], o.state, MTLLoadActionClear);
    [blocker commit];
    ASSERT_FALSE(dispatch_semaphore_wait(inBlock, dispatch_time(DISPATCH_TIME_NOW, 10 * int64_t(NSEC_PER_SEC))));

    id<MTLCommandBuffer> cb = [queue commandBuffer];
    for (int i = 0; i < 48; ++i)
        drawPass(cb, targets[size_t(i % 4)], o.state, i < 4 ? MTLLoadActionClear : MTLLoadActionLoad);
    [cb commit];
    blockGuard.release();

    [blocker waitUntilCompleted];
    [cb waitUntilCompleted];
    ASSERT_EQ(cb.status, MTLCommandBufferStatusCompleted) << text(cb.error);

    size_t jobsSubmitted = 0;
    {
        std::lock_guard<std::mutex> l(kernel_model::callLock);
        jobsSubmitted = m.jobs.size() - jobsBefore - 1u;
    }
    EXPECT_GE(jobsSubmitted, 5u) << "RenderServer 48-encoder CB must split past the old 3-range cap";
    EXPECT_LE(jobsSubmitted, 8u);
}

}  // namespace

TEST(GM20BFacadeRuntimePacing, PassReadFastHitsMipLevelAndRotatedTargets)
{
    switch_ios::test::ExpectPassesInFreshProcess(passReadFastHitsMipLevelAndRotatedTargets);
}

TEST(GM20BFacadeRuntimePacing, DirectCommitFusesConsecutiveLoadPassesAndStopsOnTargetSample)
{
    switch_ios::test::ExpectPassesInFreshProcess(directCommitFusesConsecutiveLoadPassesAndStopsOnTargetSample);
}

TEST(GM20BFacadeRuntimePacing, EncodeAheadFusesClosedPasses)
{
    switch_ios::test::ExpectPassesInFreshProcess(encodeAheadFusesClosedPasses);
}

TEST(GM20BFacadeRuntimePacing, PackReadyComputeEncodesAheadAndEarlySchedules)
{
    switch_ios::test::ExpectPassesInFreshProcess(packReadyComputeEncodesAheadAndEarlySchedules);
}

TEST(GM20BFacadeRuntimePacing, RenderServerLargeCommandBufferSplitsBeyondThreeRanges)
{
    switch_ios::test::ExpectPassesInFreshProcess(renderServerLargeCommandBufferSplitsBeyondThreeRanges);
}
