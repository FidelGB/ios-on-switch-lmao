// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "SwitchNVDECCompletions.h"
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/thread_call.h>
#include <string.h>
#include "nvidia/clc5b0.h"
#include "nvidia/nvdec_drv.h"
#include "../TegraGM20B/SwitchGpuBacking.h"
#include "../../kits/SwitchDMA/SwitchDcache.h"

namespace {
// A connection's submits are serialized, so at most one waits for queue room beside the queue's own jobs.
constexpr uint32_t kRecords = 2 * SwitchNVDECQueue::kSlots;

struct Record {
    SwitchNVDECCompletions *owner;
    Record *next;
    switch_gpu_backing *backing;  // null: free
    const volatile uint8_t *status;
    size_t statusBytes;
    io_user_reference_t arguments[SWITCH_NVDEC_COMPLETION_ARGS];
    IOReturn result;
};
}  // namespace

struct SwitchNVDECCompletions {
    IOLock *lock;
    SwitchNVDECCompletionPort ops;
    uint32_t references;
    uint32_t sending, portWaiters;
    mach_port_t port;
    OSAsyncReference64 reference;
    bool closed;
    Record records[kRecords];
};

namespace {
IOLock *gWorkerLock;
thread_call_t gWorker;
Record *gHead, *gTail;
uint32_t gPending, gDrainWaiters;
bool gWorkerRunning;

void drop(SwitchNVDECCompletions *completions)
{
    if (__atomic_sub_fetch(&completions->references, 1u, __ATOMIC_ACQ_REL))
        return;
    IOLockFree(completions->lock);
    IODelete(completions, SwitchNVDECCompletions, 1);
}

void deliver(Record *record)
{
    auto *completions = record->owner;
    auto *backing = record->backing;
    io_user_reference_t arguments[SWITCH_NVDEC_COMPLETION_ARGS];
    memcpy(arguments, record->arguments, sizeof(arguments));
    const IOReturn result = record->result;

    OSAsyncReference64 ref;
    bool hasPort = false;
    IOLockLock(completions->lock);
    record->backing = nullptr;
    if (completions->port != MACH_PORT_NULL) {
        memcpy(ref, completions->reference, sizeof(ref));
        ++completions->sending;
        hasPort = true;
    }
    IOLockUnlock(completions->lock);

    if (hasPort) {
        completions->ops.send(ref, result, arguments, SWITCH_NVDEC_COMPLETION_ARGS);
        IOLockLock(completions->lock);
        if (!--completions->sending && completions->portWaiters)
            IOLockWakeup(completions->lock, &completions->sending, false);
        IOLockUnlock(completions->lock);
    }
    switch_gpu_backing_release(backing);
    drop(completions);
}

void workerRun(thread_call_param_t, thread_call_param_t)
{
    IOLockLock(gWorkerLock);
    gWorkerRunning = true;
    while (gHead) {
        Record *record = gHead;
        gHead = record->next;
        if (!gHead)
            gTail = nullptr;
        record->next = nullptr;
        IOLockUnlock(gWorkerLock);

        deliver(record);

        IOLockLock(gWorkerLock);
        --gPending;
    }
    gWorkerRunning = false;
    if (gDrainWaiters)
        IOLockWakeup(gWorkerLock, &gPending, false);
    IOLockUnlock(gWorkerLock);
}

void completed(void *context, uint32_t fence, int result)
{
    auto *record = static_cast<Record *>(context);
    nvdec_status_s status;
    switch_dcache_invalidate(record->status, record->statusBytes);
    memcpy(&status, const_cast<const uint8_t *>(record->status), sizeof(status));
    record->arguments[0] = fence;
    record->arguments[1] = status.error_status;
    record->arguments[2] = status.mbs_correctly_decoded;
    record->result = result ? kIOReturnIOError : kIOReturnSuccess;
    record->next = nullptr;

    IOLockLock(gWorkerLock);
    if (gTail)
        gTail->next = record;
    else
        gHead = record;
    gTail = record;
    ++gPending;
    IOLockUnlock(gWorkerLock);
    thread_call_enter(gWorker);
}

const TegraNVDECEntry *statusEntry(const TegraNVDECSubmit &submit)
{
    for (uint32_t i = 0; i < submit.entry_count && i < TEGRA_NVDEC_MAX_ENTRIES; ++i)
        if (submit.entries[i].method == NVC5B0_SET_NVDEC_STATUS_OFFSET &&
            submit.entries[i].kind == TEGRA_NVDEC_ENTRY_RELOC)
            return &submit.entries[i];
    return nullptr;
}
}  // namespace

bool switch_nvdec_completions_start()
{
    if (gWorker)
        return true;
    gWorkerLock = IOLockAlloc();
    if (!gWorkerLock)
        return false;
    gWorker = thread_call_allocate_with_options(workerRun, nullptr, THREAD_CALL_PRIORITY_KERNEL,
                                                THREAD_CALL_OPTIONS_ONCE);
    if (!gWorker) {
        IOLockFree(gWorkerLock);
        gWorkerLock = nullptr;
        return false;
    }
    gHead = gTail = nullptr;
    gPending = gDrainWaiters = 0;
    gWorkerRunning = false;
    return true;
}

void switch_nvdec_completions_drain()
{
    if (!gWorkerLock)
        return;
    IOLockLock(gWorkerLock);
    while (gPending || gWorkerRunning) {
        ++gDrainWaiters;
        IOLockSleep(gWorkerLock, &gPending, THREAD_UNINT);
        --gDrainWaiters;
    }
    IOLockUnlock(gWorkerLock);
}

void switch_nvdec_completions_stop()
{
    switch_nvdec_completions_drain();
    if (gWorker) {
        thread_call_cancel_wait(gWorker);
        thread_call_free(gWorker);
        gWorker = nullptr;
    }
    if (gWorkerLock) {
        IOLockFree(gWorkerLock);
        gWorkerLock = nullptr;
    }
}

SwitchNVDECCompletions *switch_nvdec_completions_create(const SwitchNVDECCompletionPort &ops)
{
    if (!gWorker)
        return nullptr;
    auto *completions = IONewZero(SwitchNVDECCompletions, 1);
    if (!completions)
        return nullptr;
    completions->lock = IOLockAlloc();
    if (!completions->lock) {
        IODelete(completions, SwitchNVDECCompletions, 1);
        return nullptr;
    }
    completions->ops = ops;
    completions->references = 1;
    for (auto &record : completions->records)
        record.owner = completions;
    return completions;
}

void switch_nvdec_completions_release(SwitchNVDECCompletions *completions)
{
    if (!completions)
        return;
    switch_nvdec_completions_close(completions);
    drop(completions);
}

IOReturn switch_nvdec_completions_listen(SwitchNVDECCompletions *completions, mach_port_t port, task_t task)
{
    if (!completions || port == MACH_PORT_NULL)
        return kIOReturnBadArgument;
    IOLockLock(completions->lock);
    if (completions->closed) {
        IOLockUnlock(completions->lock);
        return kIOReturnNotOpen;
    }
    const mach_port_t old = completions->port;
    __atomic_store_n(&completions->port, port, __ATOMIC_RELEASE);
    completions->ops.refer(completions->reference, port, task);
    while (old != MACH_PORT_NULL && completions->sending) {
        ++completions->portWaiters;
        IOLockSleep(completions->lock, &completions->sending, THREAD_UNINT);
        --completions->portWaiters;
    }
    IOLockUnlock(completions->lock);
    if (old != MACH_PORT_NULL)
        IOUserClient::releaseNotificationPort(old);
    return kIOReturnSuccess;
}

void switch_nvdec_completions_close(SwitchNVDECCompletions *completions)
{
    IOLockLock(completions->lock);
    completions->closed = true;
    const mach_port_t old = completions->port;
    __atomic_store_n(&completions->port, MACH_PORT_NULL, __ATOMIC_RELEASE);
    memset(completions->reference, 0, sizeof(completions->reference));
    while (old != MACH_PORT_NULL && completions->sending) {
        ++completions->portWaiters;
        IOLockSleep(completions->lock, &completions->sending, THREAD_UNINT);
        --completions->portWaiters;
    }
    IOLockUnlock(completions->lock);
    if (old != MACH_PORT_NULL)
        IOUserClient::releaseNotificationPort(old);
}

int switch_nvdec_completions_arm(SwitchNVDECCompletions *completions, const TegraNVDECSubmit *submit,
                                 TegraNVDECResolve resolve, void *context, SwitchNVDECCompletion *out)
{
    *out = {};
    if (!completions || __atomic_load_n(&completions->port, __ATOMIC_ACQUIRE) == MACH_PORT_NULL)
        return 0;
    const TegraNVDECEntry *entry = submit ? statusEntry(*submit) : nullptr;
    TegraNVDECBlock block = {};
    if (!entry || !resolve(context, entry->value, &block) || !block.backing || block.size < sizeof(nvdec_status_s) ||
        entry->offset > block.size - sizeof(nvdec_status_s))
        return 0;
    // nvdec_status_s is 56 bytes in a 256-byte-aligned slot; rounding up to a full 64-byte line lets
    // switch_dcache_invalidate issue dc ivac instead of dc civac on the tail line.
    const size_t statusBytes =
        !(entry->offset & (SWITCH_DCACHE_LINE - 1)) && entry->offset + SWITCH_DCACHE_LINE <= block.size
            ? SWITCH_DCACHE_LINE
            : sizeof(nvdec_status_s);
    IOLockLock(completions->lock);
    Record *record = nullptr;
    for (uint32_t i = 0; completions->port != MACH_PORT_NULL && !record && i < kRecords; ++i)
        if (!completions->records[i].backing)
            record = &completions->records[i];
    const bool listening = completions->port != MACH_PORT_NULL;
    if (record) {
        record->backing = block.backing;
        record->status = block.va + entry->offset;
        record->statusBytes = statusBytes;
        switch_gpu_backing_retain(block.backing);
        __atomic_fetch_add(&completions->references, 1u, __ATOMIC_RELAXED);
    }
    IOLockUnlock(completions->lock);
    if (record)
        *out = {completed, record};
    return listening && !record ? -12 : 0;
}

void switch_nvdec_completions_disarm(const SwitchNVDECCompletion *armed)
{
    if (!armed || armed->done != completed)
        return;
    auto *record = static_cast<Record *>(armed->context);
    auto *completions = record->owner;
    auto *backing = record->backing;
    IOLockLock(completions->lock);
    record->backing = nullptr;
    IOLockUnlock(completions->lock);
    switch_gpu_backing_release(backing);
    drop(completions);
}
