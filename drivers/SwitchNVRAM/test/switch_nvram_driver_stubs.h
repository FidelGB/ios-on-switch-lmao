// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/mount.h>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#ifndef FREAD
#define FREAD 0x0001
#endif
#ifndef FWRITE
#define FWRITE 0x0002
#endif
#ifndef F_FULLFSYNC
#define F_FULLFSYNC 51
#endif
#ifndef MNT_WAIT
#define MNT_WAIT 1
#endif

using IOReturn = int32_t;
using IOOptionBits = uint32_t;
using IOByteCount = uint64_t;
using UInt8 = uint8_t;
using UInt32 = uint32_t;
using vm_size_t = size_t;
using boolean_t = int;
using kern_return_t = int;
using wait_result_t = int;
using IOPMPowerFlags = unsigned long;

constexpr IOReturn kIOReturnSuccess = 0;
constexpr IOReturn kIOReturnNotReady = -536870184;
constexpr IOReturn kIOReturnBadArgument = -536870206;

constexpr kern_return_t KERN_SUCCESS = 0;
constexpr kern_return_t KERN_FAILURE = 5;
constexpr int THREAD_UNINT = 0;
constexpr uint32_t kMillisecondScale = 1000000u;

constexpr UInt32 kIOMessageSystemWillSleep = 0xe0000280u;
constexpr UInt32 kIOMessageSystemWillNotSleep = 0xe0000290u;
constexpr UInt32 kIOMessageSystemWillPowerOn = 0xe0000320u;
constexpr UInt32 kIOMessageSystemHasPoweredOn = 0xe0000300u;
constexpr UInt32 kIOMessageSystemPagingOff = 0xe0000255u;

constexpr int UIO_READ = 0;
constexpr int UIO_WRITE = 1;
constexpr int UIO_SYSSPACE = 2;
#ifndef IO_NOAUTH
#define IO_NOAUTH 1
#endif
#ifndef IO_UNIT
#define IO_UNIT 2
#endif

struct vnode {};

constexpr vnode_t NULLVP = nullptr;
using vfs_context_t = void *;

inline vfs_context_t vfs_context_kernel()
{
    return nullptr;
}

inline void *vfs_context_ucred(vfs_context_t)
{
    return nullptr;
}

inline void *vfs_context_proc(vfs_context_t)
{
    return nullptr;
}

inline void IOLog(const char *, ...)
{}

#define IONewZeroData(type, count) static_cast<type *>(std::calloc((count), sizeof(type)))
#define IODeleteData(ptr, type, count) \
    do {                               \
        (void)sizeof(type);            \
        (void)(count);                 \
        std::free(ptr);                \
    } while (0)

namespace nvram_stub {
inline unsigned gFailLockAllocAfter = 0xffffffffu;
inline unsigned gLockAllocCalls = 0;
inline unsigned gFailThreadCallAfter = 0xffffffffu;
inline unsigned gThreadCallAllocCalls = 0;
inline unsigned gCancelWaitCalls = 0;
inline unsigned gPowerRemoveCalls = 0;
inline std::vector<uint32_t> gThreadCallOptions;
}  // namespace nvram_stub

struct IOLock {
    std::mutex mutex;
    std::condition_variable cv;
    bool freed = false;
};

inline IOLock *IOLockAlloc()
{
    if (nvram_stub::gLockAllocCalls++ >= nvram_stub::gFailLockAllocAfter)
        return nullptr;
    return new IOLock;
}

inline void IOLockFree(IOLock *lock)
{
    lock->freed = true;
    delete lock;
}

inline void IOLockLock(IOLock *lock) __attribute__((no_thread_safety_analysis))
{
    lock->mutex.lock();
}

inline void IOLockUnlock(IOLock *lock) __attribute__((no_thread_safety_analysis))
{
    lock->mutex.unlock();
}

inline int IOLockSleep(IOLock *lock, void *, int) __attribute__((no_thread_safety_analysis))
{
    std::unique_lock<std::mutex> ul(lock->mutex, std::adopt_lock);
    lock->cv.wait(ul);
    ul.release();
    return 0;
}

inline void IOLockWakeup(IOLock *lock, void *, bool oneThread)
{
    if (oneThread) {
        lock->cv.notify_one();
    } else {
        lock->cv.notify_all();
    }
}

inline void clock_interval_to_deadline(uint32_t interval, uint32_t scale, uint64_t *result)
{
    *result = static_cast<uint64_t>(interval) * static_cast<uint64_t>(scale);
}

using thread_t = void *;
constexpr thread_t THREAD_NULL = nullptr;
using thread_continue_t = void (*)(void *, wait_result_t);

inline kern_return_t kernel_thread_start(thread_continue_t cont, void *param, thread_t *out)
{
    auto *t = new std::thread([cont, param] {
        cont(param, 0);
    });
    t->detach();
    delete t;
    if (out)
        *out = reinterpret_cast<thread_t>(1);
    return KERN_SUCCESS;
}

inline void thread_deallocate(thread_t)
{}

inline thread_t current_thread()
{
    return reinterpret_cast<thread_t>(1);
}

inline void thread_terminate(thread_t)
{}

using thread_call_param_t = void *;
using thread_call_func_t = void (*)(thread_call_param_t, thread_call_param_t);
using thread_call_priority_t = int;
using thread_call_options_t = uint32_t;

constexpr thread_call_priority_t THREAD_CALL_PRIORITY_KERNEL = 1;
constexpr thread_call_priority_t THREAD_CALL_PRIORITY_LOW = 3;
constexpr thread_call_options_t THREAD_CALL_OPTIONS_ONCE = 1u;

struct thread_call {
    thread_call_func_t func = nullptr;
    thread_call_param_t param0 = nullptr;
    thread_call_options_t options = 0;
    std::mutex mu;
    std::condition_variable cv;
    bool pending = false;
    bool delayed = false;
    bool running = false;
    bool shutdown = false;
    std::thread worker;
};

using thread_call_t = thread_call *;

inline thread_call_t thread_call_allocate_with_options(thread_call_func_t func, thread_call_param_t param0,
                                                       thread_call_priority_t, thread_call_options_t options)
{
    nvram_stub::gThreadCallOptions.push_back(options);
    if (nvram_stub::gThreadCallAllocCalls++ >= nvram_stub::gFailThreadCallAfter)
        return nullptr;
    auto *call = new thread_call;
    call->func = func;
    call->param0 = param0;
    call->options = options;
    call->worker = std::thread([call] {
        std::unique_lock<std::mutex> lock(call->mu);
        for (;;) {
            call->cv.wait(lock, [call] {
                return call->pending || call->shutdown;
            });
            if (call->shutdown && !call->pending)
                return;
            if (!call->pending)
                continue;
            call->pending = false;
            call->delayed = false;
            call->running = true;
            lock.unlock();
            call->func(call->param0, nullptr);
            lock.lock();
            call->running = false;
            call->cv.notify_all();
        }
    });
    return call;
}

inline boolean_t thread_call_enter(thread_call_t call)
{
    bool wasPending = false;
    {
        const std::lock_guard<std::mutex> guard(call->mu);
        wasPending = call->pending || call->delayed;
        call->delayed = false;
        call->pending = true;
    }
    call->cv.notify_all();
    return wasPending ? 1 : 0;
}

inline boolean_t thread_call_enter_delayed(thread_call_t call, uint64_t)
{
    const std::lock_guard<std::mutex> guard(call->mu);
    const bool wasPending = call->pending || call->delayed;
    call->delayed = true;
    return wasPending ? 1 : 0;
}

inline boolean_t thread_call_cancel_wait(thread_call_t call)
{
    ++nvram_stub::gCancelWaitCalls;
    std::unique_lock<std::mutex> lock(call->mu);
    const bool cancelled = call->pending || call->delayed;
    call->pending = false;
    call->delayed = false;
    call->cv.wait(lock, [call] {
        return !call->running;
    });
    return cancelled ? 1 : 0;
}

inline boolean_t thread_call_free(thread_call_t call)
{
    {
        const std::lock_guard<std::mutex> guard(call->mu);
        call->shutdown = true;
    }
    call->cv.notify_all();
    if (call->worker.joinable())
        call->worker.join();
    delete call;
    return 1;
}

class OSObject {
public:
    virtual ~OSObject() = default;

    void retain() const
    {
        refs_.fetch_add(1, std::memory_order_relaxed);
    }

    void release() const
    {
        if (refs_.fetch_sub(1, std::memory_order_acq_rel) == 1 && heapOwned_)
            delete this;
    }

    virtual void free()
    {}

    bool heapOwned_ = false;
    mutable std::atomic<int> refs_{1};
};

#define OSSafeReleaseNULL(ptr) \
    do {                       \
        if (ptr) {             \
            (ptr)->release();  \
            (ptr) = nullptr;   \
        }                      \
    } while (0)

template <typename T> inline T *nvramStubDynamicCast(const OSObject *obj)
{
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-const-cast): mirrors XNU OSDynamicCast(cls, const OSObject *)
    return dynamic_cast<T *>(const_cast<OSObject *>(obj));
}

#define OSDynamicCast(cls, obj) (nvramStubDynamicCast<cls>(obj))
#define OSDeclareDefaultStructors(cls)
#define OSDefineMetaClassAndStructors(cls, super)
#define OSTypeAlloc(cls)      \
    ([] {                     \
        auto *p = new cls;    \
        p->heapOwned_ = true; \
        return p;             \
    }())

class OSData : public OSObject {
public:
    OSData(const void *bytes, size_t len)
        : data_(static_cast<const uint8_t *>(bytes), static_cast<const uint8_t *>(bytes) + len)
    {}

    size_t getLength() const
    {
        return data_.size();
    }

    const void *getBytesNoCopy() const
    {
        return data_.data();
    }

private:
    std::vector<uint8_t> data_;
};

class OSDictionary : public OSObject {};

class IORegistryPlane {};

extern const IORegistryPlane *gIODTPlane;

class IORegistryEntry : public OSObject {
public:
    static IORegistryEntry *fromPath(const char *path, const IORegistryPlane *plane = nullptr);

    virtual OSObject *getProperty(const char *) const
    {
        return nullptr;
    }
};

class IONotifier : public OSObject {
public:
    void remove()
    {
        ++nvram_stub::gPowerRemoveCalls;
        release();
    }
};

class IOPMrootDomain;
using IOServiceInterestHandler = IOReturn (*)(void *, void *, UInt32, class IOService *, void *, vm_size_t);

struct IOPowerStateChangeNotification {
    void *powerRef;
    unsigned long returnValue;
    unsigned long stateNumber;
    IOPMPowerFlags stateFlags;
};

class IOService : public IORegistryEntry {
public:
    static IOService *getResourceService();
    static IOPMrootDomain *getPMRootDomain();
    static OSDictionary *serviceMatching(const char *name);
    static IOService *copyMatchingService(OSDictionary *matching);

    virtual bool init()
    {
        return true;
    }

    virtual bool attach(IOService *)
    {
        return true;
    }

    virtual void detach(IOService *)
    {}

    virtual bool start(IOService *)
    {
        return true;
    }

    virtual void stop(IOService *)
    {
        ++stopCalls;
    }

    void free() override
    {
        ++freeCalls;
    }

    virtual void registerService(IOOptionBits = 0)
    {}

    unsigned stopCalls = 0;
    unsigned freeCalls = 0;
};

class IOPMrootDomain : public IOService {};

class IODTNVRAM : public IOService {
public:
    virtual void sync()
    {
        ++syncCalls;
        if (onSync)
            onSync();
    }

    unsigned syncCalls = 0;
    void (*onSync)() = nullptr;
};

class IONVRAMController : public IOService {
public:
    void registerService(IOOptionBits options = 0) override
    {
        IOService::registerService(options);
    }

    virtual void sync()
    {}

    virtual IOReturn select(uint32_t)
    {
        return kIOReturnSuccess;
    }

    virtual IOReturn eraseBank()
    {
        return kIOReturnSuccess;
    }

    virtual IOReturn read(IOByteCount, UInt8 *, IOByteCount) = 0;
    virtual IOReturn write(IOByteCount, UInt8 *, IOByteCount) = 0;
};

extern "C" {
int vnode_open(const char *path, int fmode, int cmode, int flags, vnode_t *vpp, vfs_context_t ctx);
int vn_rdwr(int rw, vnode_t vp, caddr_t base, int len, off_t offset, int segflg, int ioflg, void *cred, int *aresid,
            void *p);
int VNOP_FSYNC(vnode_t vp, int waitfor, vfs_context_t ctx);
int VNOP_IOCTL(vnode_t vp, unsigned long command, caddr_t data, int fflag, vfs_context_t ctx);
int vnode_close(vnode_t vp, int flags, vfs_context_t ctx);
IONotifier *registerPrioritySleepWakeInterest(IOServiceInterestHandler handler, void *self, void *ref = nullptr);
IOReturn acknowledgeSleepWakeNotification(void *PMrefcon);
}
