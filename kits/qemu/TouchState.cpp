// SPDX-License-Identifier: BSD-2-Clause-Patent
// The finger set NativeHidInput reports as its touch screen, published under a sequence lock: the producer makes
// native_touch_seq odd, writes count, identifiers and positions (x 0..30480, y 0..20320), then makes it even again.
// On sheng the touch panel probe (TouchProbe.cpp) defines and writes them; on this board VirtioInput.cpp writes them
// from QEMU's tablet, and UniXNU's live-hid.py mailbox through the debugger.
//
// NativeHidInput sends a report when told a frame is out, not on a timer: it registers its sink here
// (native_touch_set_sink), and the producer calls native_touch_published once it has made the sequence even.
#include <stdint.h>
#include <IOKit/IOLocks.h>

extern "C" {
volatile uint32_t native_touch_seq, native_touch_count, native_touch_hid_reports;
volatile int native_touch_xs[12], native_touch_ys[12], native_touch_ids[12];
void native_touch_set_sink(void (*sink)(void *), void *context);
void native_touch_published(void);
}

namespace {
IOSimpleLock *gSinkLock;
void (*gSink)(void *);
void *gSinkContext;

IOSimpleLock *sinkLock()
{
    IOSimpleLock *existing = __atomic_load_n(&gSinkLock, __ATOMIC_ACQUIRE);
    if (existing)
        return existing;
    IOSimpleLock *created = IOSimpleLockAlloc();
    if (!created)
        return nullptr;
    if (!__atomic_compare_exchange_n(&gSinkLock, &existing, created, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        IOSimpleLockFree(created);
        return existing;
    }
    return created;
}
}  // namespace

void native_touch_set_sink(void (*sink)(void *), void *context)
{
    IOSimpleLock *lock = sinkLock();
    if (!lock)
        return;
    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(lock);
    gSink = sink;
    gSinkContext = context;
    IOSimpleLockUnlockEnableInterrupt(lock, state);
}

void native_touch_published(void)
{
    IOSimpleLock *lock = __atomic_load_n(&gSinkLock, __ATOMIC_ACQUIRE);
    if (!lock)
        return;
    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(lock);
    void (*const sink)(void *) = gSink;
    void *const context = gSinkContext;
    IOSimpleLockUnlockEnableInterrupt(lock, state);
    if (sink)
        sink(context);
}
