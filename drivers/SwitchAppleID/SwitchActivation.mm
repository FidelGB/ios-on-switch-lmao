// SPDX-License-Identifier: BSD-2-Clause-Patent
// mobileactivationd queries development-fuse MobileGestalt keys and -[DeviceType should_hactivate]
// to short-circuit activation state to "Activated" when no Secure Enclave fuse is present.
// Leave -[MobileActivationDaemon getActivationStateWithCompletionBlock:] untouched so Apple's
// own dealwith_activation produces the NSDictionary reply format MadGate expects.
#import "SwitchActivation.h"

#include <objc/runtime.h>
#include <os/log.h>
#include <stdlib.h>
#include <string.h>

#if !SWITCH_APPLEID_TEST
extern "C" CFTypeRef MGCopyAnswer(CFStringRef key);
static BOOL switch_activation_is_target;
#endif

static NSError *switch_activation_error(NSString *reason)
{
    return [NSError errorWithDomain:@"com.brunostjohn.switch.activation"
                               code:1
                           userInfo:@{NSLocalizedDescriptionKey : reason}];
}

BOOL switch_activation_forced_answer(CFStringRef key, int *value)
{
    char name[64];
    if (!key || !value || !CFStringGetCString(key, name, sizeof(name), kCFStringEncodingUTF8))
        return NO;
    if (!strcmp(name, "CertificateProductionStatus") || !strcmp(name, "EffectiveProductionStatusAp")) {
        *value = 0;
        return YES;
    }
    if (!strcmp(name, "CertificateSecurityMode") || !strcmp(name, "EffectiveSecurityModeSEP")) {
        *value = 1;
        return YES;
    }
    return NO;
}

CFTypeRef switch_activation_copy_answer(CFStringRef key, BOOL active, CFTypeRef (*fallback)(CFStringRef))
{
    int forced = 0;
    if (active && switch_activation_forced_answer(key, &forced))
        return CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &forced);
    return fallback ? fallback(key) : NULL;
}

#if !SWITCH_APPLEID_TEST
static CFTypeRef switch_mg_copy_answer(CFStringRef key)
{
    return switch_activation_copy_answer(key, switch_activation_is_target, MGCopyAnswer);
}

__attribute__((used)) static const struct {
    const void *replacement;
    const void *original;
} switch_mg_interpose[] __attribute__((section("__DATA,__interpose"))) = {
    {reinterpret_cast<const void *>(switch_mg_copy_answer), reinterpret_cast<const void *>(MGCopyAnswer)},
};
#endif

static BOOL switch_should_hactivate(id self, SEL selector)
{
    (void)self;
    (void)selector;
    return YES;
}

static BOOL switch_is_own_method(Class cls, Method method, SEL selector)
{
    Class superclass = class_getSuperclass(cls);
    return !superclass || method != class_getInstanceMethod(superclass, selector);
}

static BOOL switch_matches_should_hactivate(Method method)
{
    if (method_getNumberOfArguments(method) != 2)
        return NO;
    char *ret = method_copyReturnType(method);
    char *arg0 = method_copyArgumentType(method, 0);
    char *arg1 = method_copyArgumentType(method, 1);
    BOOL ok =
        ret && arg0 && arg1 && (!strcmp(ret, "B") || !strcmp(ret, "c")) && !strcmp(arg0, "@") && !strcmp(arg1, ":");
    free(ret);
    free(arg0);
    free(arg1);
    return ok;
}

BOOL switch_activation_activate_class(Class deviceType, NSError **error)
{
    if (!deviceType)
        return YES;
    SEL selector = sel_registerName("should_hactivate");
    Method method = class_getInstanceMethod(deviceType, selector);
    if (method && switch_is_own_method(deviceType, method, selector)) {
        if (!switch_matches_should_hactivate(method)) {
            if (error)
                *error = switch_activation_error(@"Unexpected -[DeviceType should_hactivate] ABI");
            return NO;
        }
        class_replaceMethod(deviceType, selector, reinterpret_cast<IMP>(switch_should_hactivate),
                            method_getTypeEncoding(method));
    }
    return YES;
}

BOOL switch_activation_activate(NSError **error)
{
    return switch_activation_activate_class(objc_getClass("DeviceType"), error);
}

#if !SWITCH_APPLEID_TEST
__attribute__((constructor)) static void switch_activation_start(void)
{
    const char *name = getprogname();
    switch_activation_is_target = name != NULL && strcmp(name, "mobileactivationd") == 0;
    if (!switch_activation_is_target)
        return;
    @autoreleasepool {
        NSError *error = nil;
        if (!switch_activation_activate(&error)) {
            os_log_error(OS_LOG_DEFAULT, "SwitchActivation: %{public}@", error);
        }
    }
}
#endif
