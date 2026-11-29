// SPDX-License-Identifier: BSD-2-Clause-Patent
#if !SWITCH_APPLEID_TEST && SWITCH_DEBUG
#import <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <errno.h>
#include <fcntl.h>
#include <os/log.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <unistd.h>

extern "C" CFTypeRef MGCopyAnswer(CFStringRef key);

// Do not use thread_local here: libsystem_malloc invokes sysctlbyname inside libSystem_initializer before dyld
// initializes TLV thunks, so any TLV reference in an interposed libSystem hook aborts with _tlv_bootstrap_error.
static bool switch_adid_trace_active;
static const char *switch_trace_tag = "SwitchADID";
static pthread_key_t switch_adid_in_log_key;

struct SwitchTraceGuard {
    int saved_errno;
    bool entered;

    SwitchTraceGuard() : saved_errno(errno), entered(false)
    {
        if (!pthread_getspecific(switch_adid_in_log_key)) {
            pthread_setspecific(switch_adid_in_log_key, reinterpret_cast<void *>(1));
            entered = true;
        }
    }

    ~SwitchTraceGuard()
    {
        if (entered) {
            pthread_setspecific(switch_adid_in_log_key, NULL);
        }
        errno = saved_errno;
    }
};

static void switch_trace_log_cf(const char *fn, CFStringRef key, CFTypeRef result)
{
    char keyBuf[64] = "(non-string)";
    if (key && CFGetTypeID(key) == CFStringGetTypeID()) {
        CFStringGetCString(key, keyBuf, sizeof(keyBuf), kCFStringEncodingUTF8);
    }
    if (!result) {
        os_log(OS_LOG_DEFAULT, "%{public}s: %{public}s(%{public}s) -> NULL", switch_trace_tag, fn, keyBuf);
    } else if (CFGetTypeID(result) == CFStringGetTypeID()) {
        char valBuf[64] = "(unprintable)";
        CFStringGetCString(static_cast<CFStringRef>(result), valBuf, sizeof(valBuf), kCFStringEncodingUTF8);
        os_log(OS_LOG_DEFAULT, "%{public}s: %{public}s(%{public}s) -> str(len=%ld) %{public}s", switch_trace_tag, fn,
               keyBuf, static_cast<long>(CFStringGetLength(static_cast<CFStringRef>(result))), valBuf);
    } else if (CFGetTypeID(result) == CFDataGetTypeID()) {
        os_log(OS_LOG_DEFAULT, "%{public}s: %{public}s(%{public}s) -> data(len=%ld)", switch_trace_tag, fn, keyBuf,
               static_cast<long>(CFDataGetLength(static_cast<CFDataRef>(result))));
    } else if (CFGetTypeID(result) == CFNumberGetTypeID()) {
        int64_t val = 0;
        CFNumberGetValue(static_cast<CFNumberRef>(result), kCFNumberSInt64Type, &val);
        os_log(OS_LOG_DEFAULT, "%{public}s: %{public}s(%{public}s) -> num(%lld)", switch_trace_tag, fn, keyBuf,
               static_cast<long long>(val));
    } else {
        os_log(OS_LOG_DEFAULT, "%{public}s: %{public}s(%{public}s) -> type=%lu", switch_trace_tag, fn, keyBuf,
               static_cast<unsigned long>(CFGetTypeID(result)));
    }
}

static CFMutableDictionaryRef switch_trace_io_service_matching(const char *name)
{
    CFMutableDictionaryRef result = IOServiceMatching(name);
    if (__builtin_expect(switch_adid_trace_active, 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            os_log(OS_LOG_DEFAULT, "%{public}s: IOServiceMatching(%{public}s) -> %p", switch_trace_tag,
                   name ? name : "(null)", result);
        }
    }
    return result;
}

static CFMutableDictionaryRef switch_trace_io_service_name_matching(const char *name)
{
    CFMutableDictionaryRef result = IOServiceNameMatching(name);
    if (__builtin_expect(switch_adid_trace_active, 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            os_log(OS_LOG_DEFAULT, "%{public}s: IOServiceNameMatching(%{public}s) -> %p", switch_trace_tag,
                   name ? name : "(null)", result);
        }
    }
    return result;
}

static io_service_t switch_trace_io_get_matching_service(mach_port_t mainPort, CFDictionaryRef matching)
{
    io_service_t svc = IOServiceGetMatchingService(mainPort, matching);
    if (__builtin_expect(switch_adid_trace_active, 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            os_log(OS_LOG_DEFAULT, "%{public}s: IOServiceGetMatchingService -> 0x%x", switch_trace_tag, svc);
        }
    }
    return svc;
}

static kern_return_t switch_trace_io_get_matching_services(mach_port_t mainPort, CFDictionaryRef matching,
                                                           io_iterator_t *existing)
{
    kern_return_t kr = IOServiceGetMatchingServices(mainPort, matching, existing);
    if (__builtin_expect(switch_adid_trace_active, 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            os_log(OS_LOG_DEFAULT, "%{public}s: IOServiceGetMatchingServices kr=0x%x iter=0x%x", switch_trace_tag, kr,
                   existing ? *existing : 0u);
        }
    }
    return kr;
}

static io_object_t switch_trace_io_iterator_next(io_iterator_t iterator)
{
    io_object_t obj = IOIteratorNext(iterator);
    if (__builtin_expect(switch_adid_trace_active, 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            os_log(OS_LOG_DEFAULT, "%{public}s: IOIteratorNext(0x%x) -> 0x%x", switch_trace_tag, iterator, obj);
        }
    }
    return obj;
}

static kern_return_t switch_trace_io_service_open(io_service_t service, task_port_t owningTask, uint32_t type,
                                                  io_connect_t *connect)
{
    kern_return_t kr = IOServiceOpen(service, owningTask, type, connect);
    if (__builtin_expect(switch_adid_trace_active, 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            os_log(OS_LOG_DEFAULT, "%{public}s: IOServiceOpen(svc=0x%x type=%u) kr=0x%x conn=0x%x", switch_trace_tag,
                   service, type, kr, connect ? *connect : 0u);
        }
    }
    return kr;
}

static kern_return_t switch_trace_io_connect_call_method(mach_port_t connection, uint32_t selector,
                                                         const uint64_t *input, uint32_t inputCnt,
                                                         const void *inputStruct, size_t inputStructCnt,
                                                         uint64_t *output, uint32_t *outputCnt, void *outputStruct,
                                                         size_t *outputStructCnt)
{
    kern_return_t kr = IOConnectCallMethod(connection, selector, input, inputCnt, inputStruct, inputStructCnt, output,
                                           outputCnt, outputStruct, outputStructCnt);
    if (__builtin_expect(switch_adid_trace_active, 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            os_log(OS_LOG_DEFAULT,
                   "%{public}s: IOConnectCallMethod(conn=0x%x sel=0x%x inSc=%u inSt=%zu) kr=0x%x outSc=%u outSt=%zu",
                   switch_trace_tag, connection, selector, inputCnt, inputStructCnt, kr, outputCnt ? *outputCnt : 0u,
                   outputStructCnt ? *outputStructCnt : static_cast<size_t>(0));
        }
    }
    return kr;
}

static kern_return_t switch_trace_io_connect_call_struct(mach_port_t connection, uint32_t selector,
                                                         const void *inputStruct, size_t inputStructCnt,
                                                         void *outputStruct, size_t *outputStructCnt)
{
    uint32_t in0 = 0, in1 = 0, in2 = 0, inLen = 0;
    if (inputStruct && inputStructCnt >= 12) {
        const uint32_t *words = static_cast<const uint32_t *>(inputStruct);
        in0 = words[0];
        in1 = words[1];
        in2 = words[2];
        if (inputStructCnt >= 0x224) {
            inLen = words[0x220 / 4];
        }
    }
    kern_return_t kr =
        IOConnectCallStructMethod(connection, selector, inputStruct, inputStructCnt, outputStruct, outputStructCnt);
    if (__builtin_expect(switch_adid_trace_active, 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            size_t outCnt = outputStructCnt ? *outputStructCnt : static_cast<size_t>(0);
            if (selector == 0x15 && outputStruct && outCnt >= 0x228) {
                const uint32_t *outWords = static_cast<const uint32_t *>(outputStruct);
                uint32_t outLen = outWords[0x220 / 4];
                int32_t outRc = static_cast<int32_t>(outWords[0x224 / 4]);
                os_log(OS_LOG_DEFAULT,
                       "%{public}s: IOConnectCallStructMethod(conn=0x%x sel=0x15 in=(0x%x,0x%x,0x%x,len=%u)) kr=0x%x "
                       "outLen=%u outRc=%d (0x%x)",
                       switch_trace_tag, connection, in0, in1, in2, inLen, kr, outLen, outRc,
                       static_cast<uint32_t>(outRc));
            } else if ((selector == 0x16 || selector == 0x17) && outputStruct && outCnt >= 4) {
                int32_t val = *static_cast<const int32_t *>(outputStruct);
                os_log(OS_LOG_DEFAULT,
                       "%{public}s: IOConnectCallStructMethod(conn=0x%x sel=0x%x) kr=0x%x val=%d (0x%x)",
                       switch_trace_tag, connection, selector, kr, val, static_cast<uint32_t>(val));
            } else {
                uint32_t out0 = (outputStruct && outCnt >= 4) ? *static_cast<const uint32_t *>(outputStruct) : 0u;
                os_log(OS_LOG_DEFAULT,
                       "%{public}s: IOConnectCallStructMethod(conn=0x%x sel=0x%x in=%zu) kr=0x%x out=%zu out0=0x%x",
                       switch_trace_tag, connection, selector, inputStructCnt, kr, outCnt, out0);
            }
        }
    }
    return kr;
}

static kern_return_t switch_trace_io_connect_call_scalar(mach_port_t connection, uint32_t selector,
                                                         const uint64_t *input, uint32_t inputCnt, uint64_t *output,
                                                         uint32_t *outputCnt)
{
    kern_return_t kr = IOConnectCallScalarMethod(connection, selector, input, inputCnt, output, outputCnt);
    if (__builtin_expect(switch_adid_trace_active, 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            os_log(OS_LOG_DEFAULT, "%{public}s: IOConnectCallScalarMethod(conn=0x%x sel=0x%x in=%u) kr=0x%x out=%u",
                   switch_trace_tag, connection, selector, inputCnt, kr, outputCnt ? *outputCnt : 0u);
        }
    }
    return kr;
}

static io_registry_entry_t switch_trace_io_reg_from_path(mach_port_t mainPort, const char *path)
{
    io_registry_entry_t entry = IORegistryEntryFromPath(mainPort, path);
    if (__builtin_expect(switch_adid_trace_active, 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            os_log(OS_LOG_DEFAULT, "%{public}s: IORegistryEntryFromPath(%{public}s) -> 0x%x", switch_trace_tag,
                   path ? path : "(null)", entry);
        }
    }
    return entry;
}

static CFTypeRef switch_trace_io_reg_search_cf_property(io_registry_entry_t entry, const io_name_t plane,
                                                        CFStringRef key, CFAllocatorRef allocator, IOOptionBits options)
{
    CFTypeRef result = IORegistryEntrySearchCFProperty(entry, plane, key, allocator, options);
    if (__builtin_expect(switch_adid_trace_active, 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            switch_trace_log_cf("IORegistryEntrySearchCFProperty", key, result);
        }
    }
    return result;
}

static CFTypeRef switch_trace_io_reg_create_cf_property(io_registry_entry_t entry, CFStringRef key,
                                                        CFAllocatorRef allocator, IOOptionBits options)
{
    CFTypeRef result = IORegistryEntryCreateCFProperty(entry, key, allocator, options);
    if (__builtin_expect(switch_adid_trace_active, 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            switch_trace_log_cf("IORegistryEntryCreateCFProperty", key, result);
        }
    }
    return result;
}

static CFTypeRef switch_trace_mg_copy_answer(CFStringRef key)
{
    CFTypeRef result = MGCopyAnswer(key);
    if (__builtin_expect(switch_adid_trace_active, 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            switch_trace_log_cf("MGCopyAnswer", key, result);
        }
    }
    return result;
}

static int switch_trace_sysctlbyname(const char *name, void *oldp, size_t *oldlenp, void *newp, size_t newlen)
{
    int rc = sysctlbyname(name, oldp, oldlenp, newp, newlen);
    if (__builtin_expect(switch_adid_trace_active, 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            os_log(OS_LOG_DEFAULT, "%{public}s: sysctlbyname(%{public}s) rc=%d errno=%d len=%zu", switch_trace_tag,
                   name ? name : "(null)", rc, rc ? guard.saved_errno : 0, oldlenp ? *oldlenp : static_cast<size_t>(0));
        }
    }
    return rc;
}

static int switch_trace_open_dprotected_np(const char *path, int flags, int cls, int dpflags, ...)
{
    int fd;
    if (flags & O_CREAT) {
        va_list ap;
        va_start(ap, dpflags);
        mode_t mode = static_cast<mode_t>(va_arg(ap, int));
        va_end(ap);
        fd = open_dprotected_np(path, flags, cls, dpflags, mode);
    } else {
        fd = open_dprotected_np(path, flags, cls, dpflags);
    }
    if (__builtin_expect(switch_adid_trace_active, 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            os_log(OS_LOG_DEFAULT,
                   "%{public}s: open_dprotected_np(%{public}s flags=0x%x class=%d dpflags=0x%x) fd=%d errno=%d",
                   switch_trace_tag, path ? path : "(null)", flags, cls, dpflags, fd, fd < 0 ? guard.saved_errno : 0);
        }
    }
    return fd;
}

static int switch_trace_open(const char *path, int flags, ...)
{
    int fd;
    if (flags & O_CREAT) {
        va_list ap;
        va_start(ap, flags);
        mode_t mode = static_cast<mode_t>(va_arg(ap, int));
        va_end(ap);
        fd = open(path, flags, mode);
    } else {
        fd = open(path, flags);
    }
    if (__builtin_expect(switch_adid_trace_active, 0) &&
        (!path || strncmp(path, "/System/Library/FeatureFlags/", 29) != 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            os_log(OS_LOG_DEFAULT, "%{public}s: open(%{public}s flags=0x%x) fd=%d errno=%d", switch_trace_tag,
                   path ? path : "(null)", flags, fd, fd < 0 ? guard.saved_errno : 0);
        }
    }
    return fd;
}

static int switch_trace_mkdir(const char *path, mode_t mode)
{
    int rc = mkdir(path, mode);
    if (__builtin_expect(switch_adid_trace_active, 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            os_log(OS_LOG_DEFAULT, "%{public}s: mkdir(%{public}s mode=0%o) rc=%d errno=%d", switch_trace_tag,
                   path ? path : "(null)", static_cast<unsigned>(mode), rc, rc ? guard.saved_errno : 0);
        }
    }
    return rc;
}

static int switch_trace_ftruncate(int fd, off_t length)
{
    int rc = ftruncate(fd, length);
    if (__builtin_expect(switch_adid_trace_active, 0)) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            os_log(OS_LOG_DEFAULT, "%{public}s: ftruncate(fd=%d len=%lld) rc=%d errno=%d", switch_trace_tag, fd,
                   static_cast<long long>(length), rc, rc ? guard.saved_errno : 0);
        }
    }
    return rc;
}

static void *switch_trace_mmap(void *addr, size_t len, int prot, int flags, int fd, off_t offset)
{
    void *result = mmap(addr, len, prot, flags, fd, offset);
    if (__builtin_expect(switch_adid_trace_active, 0) && fd >= 0) {
        SwitchTraceGuard guard;
        if (guard.entered) {
            os_log(OS_LOG_DEFAULT, "%{public}s: mmap(fd=%d len=%zu prot=0x%x flags=0x%x) ok=%d errno=%d",
                   switch_trace_tag, fd, len, prot, flags, result != MAP_FAILED,
                   result == MAP_FAILED ? guard.saved_errno : 0);
        }
    }
    return result;
}

__attribute__((used)) static const struct {
    const void *replacement;
    const void *original;
} switch_adid_trace_interpose[] __attribute__((section("__DATA,__interpose"))) = {
    {reinterpret_cast<const void *>(switch_trace_io_service_matching),
     reinterpret_cast<const void *>(IOServiceMatching)},
    {reinterpret_cast<const void *>(switch_trace_io_service_name_matching),
     reinterpret_cast<const void *>(IOServiceNameMatching)},
    {reinterpret_cast<const void *>(switch_trace_io_get_matching_service),
     reinterpret_cast<const void *>(IOServiceGetMatchingService)},
    {reinterpret_cast<const void *>(switch_trace_io_get_matching_services),
     reinterpret_cast<const void *>(IOServiceGetMatchingServices)},
    {reinterpret_cast<const void *>(switch_trace_io_iterator_next), reinterpret_cast<const void *>(IOIteratorNext)},
    {reinterpret_cast<const void *>(switch_trace_io_service_open), reinterpret_cast<const void *>(IOServiceOpen)},
    {reinterpret_cast<const void *>(switch_trace_io_connect_call_method),
     reinterpret_cast<const void *>(IOConnectCallMethod)},
    {reinterpret_cast<const void *>(switch_trace_io_connect_call_struct),
     reinterpret_cast<const void *>(IOConnectCallStructMethod)},
    {reinterpret_cast<const void *>(switch_trace_io_connect_call_scalar),
     reinterpret_cast<const void *>(IOConnectCallScalarMethod)},
    {reinterpret_cast<const void *>(switch_trace_io_reg_from_path),
     reinterpret_cast<const void *>(IORegistryEntryFromPath)},
    {reinterpret_cast<const void *>(switch_trace_io_reg_search_cf_property),
     reinterpret_cast<const void *>(IORegistryEntrySearchCFProperty)},
    {reinterpret_cast<const void *>(switch_trace_io_reg_create_cf_property),
     reinterpret_cast<const void *>(IORegistryEntryCreateCFProperty)},
    {reinterpret_cast<const void *>(switch_trace_mg_copy_answer), reinterpret_cast<const void *>(MGCopyAnswer)},
    {reinterpret_cast<const void *>(switch_trace_sysctlbyname), reinterpret_cast<const void *>(sysctlbyname)},
    {reinterpret_cast<const void *>(switch_trace_open_dprotected_np),
     reinterpret_cast<const void *>(open_dprotected_np)},
    {reinterpret_cast<const void *>(switch_trace_open), reinterpret_cast<const void *>(open)},
    {reinterpret_cast<const void *>(switch_trace_mkdir), reinterpret_cast<const void *>(mkdir)},
    {reinterpret_cast<const void *>(switch_trace_ftruncate), reinterpret_cast<const void *>(ftruncate)},
    {reinterpret_cast<const void *>(switch_trace_mmap), reinterpret_cast<const void *>(mmap)},
};

__attribute__((constructor)) static void switch_adid_trace_start(void)
{
    const char *name = getprogname();
    if (!name) {
        return;
    }
    if (strcmp(name, "adid") == 0) {
        switch_trace_tag = "SwitchADID";
    } else if (strcmp(name, "fairplayd.A2") == 0) {
        switch_trace_tag = "SwitchFairPlay";
    } else {
        return;
    }
    if (pthread_key_create(&switch_adid_in_log_key, NULL) == 0) {
        os_log(OS_LOG_DEFAULT, "%{public}s: trace active pid=%d", switch_trace_tag, getpid());
        switch_adid_trace_active = true;
    }
}
#endif
