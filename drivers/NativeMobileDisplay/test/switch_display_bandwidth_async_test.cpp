// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <gtest/gtest.h>
#include <mutex>
#include <string>
#include <vector>
#include "../SwitchDisplayComposition.h"
#include "../SwitchDisplayMemoryEnvelope.h"
#include "../SwitchLandscapeWindows.h"
#include "../../SwitchPower/SwitchDisplayBandwidth.h"

namespace {

using IOReturn = int;
constexpr IOReturn kIOReturnSuccess = 0;

struct OSObject {};

struct IOSimpleLock {
    std::mutex mutex;
};

IOSimpleLock *IOSimpleLockAlloc()
{
    return new IOSimpleLock;
}

void IOSimpleLockFree(IOSimpleLock *lock)
{
    delete lock;
}

__attribute__((no_thread_safety_analysis)) void IOSimpleLockLock(IOSimpleLock *lock)
{
    lock->mutex.lock();
}

__attribute__((no_thread_safety_analysis)) void IOSimpleLockUnlock(IOSimpleLock *lock)
{
    lock->mutex.unlock();
}

using thread_call_param_t = void *;
using thread_call_func_t = void (*)(thread_call_param_t, thread_call_param_t);

struct thread_call {
    thread_call_func_t func;
    thread_call_param_t param;
    bool pending;
};

using thread_call_t = thread_call *;
constexpr int THREAD_CALL_PRIORITY_KERNEL = 2, THREAD_CALL_OPTIONS_ONCE = 1;

thread_call_t thread_call_allocate_with_options(thread_call_func_t func, thread_call_param_t param, int, int)
{
    return new thread_call{func, param, false};
}

bool thread_call_enter(thread_call_t call)
{
    const bool was = call->pending;
    call->pending = true;
    return was;
}

bool thread_call_cancel_wait(thread_call_t call)
{
    const bool was = call->pending;
    call->pending = false;
    return was;
}

bool thread_call_free(thread_call_t call)
{
    delete call;
    return true;
}

std::vector<switch_display_memory_head> gEmcCalls;
int gEmcError = 0;
unsigned gRetains = 0;

void IOLog(const char *, ...)
{}

int switch_emc_display_memory_ready()
{
    return 1;
}

int switch_emc_display_memory_reserve(const switch_display_memory_head *request)
{
    gEmcCalls.push_back(*request);
    return gEmcError;
}

struct Loop {
    IOReturn runAction(IOReturn (*action)(OSObject *, void *, void *, void *, void *), OSObject *owner)
    {
        return action(owner, nullptr, nullptr, nullptr, nullptr);
    }
};

struct Display : OSObject {
    Display()
    {
        switch_display_memory_head mode{};
        mode.pixel_clock_hz = 78000000;
        mode.active_width = 720;
        mode.active_height = 1280;
        mode.total_width = 1000;
        mode.total_height = 1300;
        EXPECT_TRUE(displayMemory.configure(mode, 720, 1280, false));
    }

    ~Display()
    {
        stopDisplayMemoryWorker();
    }

    bool planeRecovering = false;
    bool entryPlaneSet[4] = {};
    using PlaneSet = switch_display::Composition;
    PlaneSet active = {};

    struct Latch {
        bool pending = false;
        int active = 0, armed = -1, superseded = -1;

        bool requested() const
        {
            return pending;
        }
    } planeLatch;

    bool planeHeldSet = false, gpuScanout = false, overlaysIdle = true, kickDeferred = false;
    unsigned kicks = 0;
    Loop loop;

    Loop *getWorkLoop()
    {
        return &loop;
    }

    void retain()
    {
        ++gRetains;
    }

    void release()
    {
        EXPECT_GT(gRetains, 0u);
        --gRetains;
    }

    void kickSwapQueue()
    {
        ++kicks;
    }

    bool planeWindowIdle() const
    {
        return overlaysIdle;
    }

    void getDisplayDimensions(uint32_t *width, uint32_t *height)
    {
        *width = 720;
        *height = 1280;
    }

    const void *firstUntaken() const
    {
        return nullptr;
    }

    const PlaneSet &planeSetOf(int) const
    {
        return active;
    }

    using Window = switch_landscape::Window;

    static Window planeWindowOf(const PlaneSet &set, unsigned index)
    {
        return switch_landscape::windowsOf(set.landscape).overlay[index];
    }

    bool landscapeOn() const
    {
        return active.landscape;
    }

#include "../SwitchDisplayBandwidthDisplay.h"
};

Display::PlaneSet overlaySet()
{
    native_planes::Layer layer;
    layer.kind = native_planes::kKindBgra;
    layer.surface.width = 1440;
    layer.surface.height = 2560;
    layer.surface.stride[0] = 1440 * 4;
    layer.surface.allocation = layer.surface.descriptorBytes = 1440ULL * 2560 * 4;
    layer.src = {0, 0, 1440, 2560};
    layer.dst = {0, 0, 720, 1280};
    Display::PlaneSet set = {};
    set.window[0].on = true;
    set.window[0].slot = 1;
    set.window[0].depth = 1;
    EXPECT_TRUE(native_planes::imageOf(layer, 720, 1280, set.window[0].image));
    return set;
}

class AsyncDisplayBandwidth : public testing::Test {
protected:
    void SetUp() override
    {
        gEmcCalls.clear();
        gEmcError = 0;
        gRetains = 0;
    }

    void TearDown() override
    {
        EXPECT_EQ(gRetains, 0u);
    }

    static void runWorker()
    {
        ASSERT_NE(Display::displayMemoryAsync.call, nullptr);
        ASSERT_TRUE(Display::displayMemoryAsync.call->pending);
        auto *call = Display::displayMemoryAsync.call;
        call->pending = false;
        call->func(call->param, nullptr);
    }
};

TEST_F(AsyncDisplayBandwidth, UncoveredRaiseQueuesAsyncAndCoveredRaiseSucceedsImmediately)
{
    Display display;
    const Display::PlaneSet set = overlaySet();

    EXPECT_FALSE(display.planeReserveBandwidth(set));
    EXPECT_TRUE(gEmcCalls.empty()) << "must not call SwitchEMC synchronously under Display gate";
    EXPECT_EQ(gRetains, 1u);

    display.kickDeferred = true;
    runWorker();
    EXPECT_EQ(gEmcCalls.size(), 1u);
    EXPECT_EQ(gEmcCalls[0].bandwidth_envelope, 1u);
    EXPECT_EQ(display.kicks, 1u);
    EXPECT_FALSE(display.kickDeferred);
    EXPECT_EQ(gRetains, 0u);

    EXPECT_TRUE(display.planeReserveBandwidth(set));
    EXPECT_EQ(gEmcCalls.size(), 1u) << "committed reservation covers raise with no EMC call";
}

TEST_F(AsyncDisplayBandwidth, RefusedReservationIsCachedWithoutReschedulingLoop)
{
    Display display;
    const Display::PlaneSet set = overlaySet();
    gEmcError = -12;

    EXPECT_FALSE(display.planeReserveBandwidth(set));
    runWorker();
    EXPECT_EQ(gEmcCalls.size(), 1u);
    EXPECT_EQ(display.kicks, 0u);
    EXPECT_EQ(gRetains, 0u);

    EXPECT_FALSE(display.planeReserveBandwidth(set));
    EXPECT_FALSE(Display::displayMemoryAsync.call->pending);
    EXPECT_EQ(gEmcCalls.size(), 1u);
}

TEST_F(AsyncDisplayBandwidth, UiPlanQueuesAsynchronouslyWithoutBlocking)
{
    Display display;
    display.applyUiMemoryPlan();
    EXPECT_TRUE(display.displayMemory.holding());
    EXPECT_TRUE(gEmcCalls.empty());
    ASSERT_TRUE(Display::displayMemoryAsync.call->pending);

    runWorker();
    ASSERT_EQ(gEmcCalls.size(), 1u);
    EXPECT_EQ(gEmcCalls[0].bandwidth_envelope, 0u);
    EXPECT_EQ(gRetains, 0u);
}

TEST_F(AsyncDisplayBandwidth, SuspendAndStopCancelPendingWorkerCleanly)
{
    Display display;
    const Display::PlaneSet set = overlaySet();

    EXPECT_FALSE(display.planeReserveBandwidth(set));
    EXPECT_EQ(gRetains, 1u);
    display.quiesceDisplayMemoryWorkerForSuspend();
    EXPECT_EQ(gRetains, 0u);
    EXPECT_FALSE(Display::displayMemoryAsync.call->pending);
    EXPECT_FALSE(display.planeReserveBandwidth(set));
    EXPECT_FALSE(Display::displayMemoryAsync.call->pending);

    display.resumeDisplayMemoryWorkerAfterResume();
    EXPECT_FALSE(display.planeReserveBandwidth(set));
    EXPECT_EQ(gRetains, 1u);
    display.stopDisplayMemoryWorker();
    EXPECT_EQ(gRetains, 0u);
    EXPECT_EQ(Display::displayMemoryAsync.call, nullptr);
    EXPECT_EQ(Display::displayMemoryAsync.lock, nullptr);
}

}  // namespace
