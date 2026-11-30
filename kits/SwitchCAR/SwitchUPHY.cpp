// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "SwitchUPHY.h"
#include <IOKit/IOLib.h>

namespace {
IOLock *gLock;
switch_uphy_listener gListener;
void *gContext;
bool gReady;

IOLock *lock()
{
    IOLock *have = __atomic_load_n(&gLock, __ATOMIC_ACQUIRE);
    if (__builtin_expect(have != nullptr, 1))
        return have;
    IOLock *made = IOLockAlloc();
    if (!made) {
        have = __atomic_load_n(&gLock, __ATOMIC_ACQUIRE);
        if (have)
            return have;
        panic("SwitchUPHY: no memory for lock");
    }
    if (__atomic_compare_exchange_n(&gLock, &have, made, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return made;
    IOLockFree(made);
    return have;
}
}  // namespace

// NOLINTNEXTLINE(misc-const-correctness): kept in gContext for the listener, which owns what it points to
extern "C" void switch_uphy_listen(switch_uphy_listener listener, void *context)
{
    IOLock *l = lock();
    IOLockLock(l);
    gListener = listener;
    gContext = context;
    IOLockUnlock(l);
}

// The flag goes first: a lane user that takes its lane lock after the listener let go sees "not ready".
extern "C" void switch_uphy_announce(bool ready)
{
    IOLock *l = lock();
    IOLockLock(l);
    gReady = ready;
    const switch_uphy_listener listener = gListener;
    void *const context = gContext;
    IOLockUnlock(l);
    if (listener)
        listener(context, ready);
}

extern "C" bool switch_uphy_ready(void)
{
    IOLock *l = lock();
    IOLockLock(l);
    const bool ready = gReady;
    IOLockUnlock(l);
    return ready;
}

extern "C" void switch_uphy_lost(void)
{
    IOLock *l = lock();
    IOLockLock(l);
    gReady = false;
    IOLockUnlock(l);
}
