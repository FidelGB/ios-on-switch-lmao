// SPDX-License-Identifier: BSD-2-Clause-Patent
// -[CLMescalSigner initInSilo:] blocks locationd's silo waiting on fairplayd, which has no
// FairPlayIOKitUserClient on this port; returning nil matches locationd's own SAP-init failure
// path (contract identified by frxncyyy/ios-denniz and oosexgang/hakios-xnu-kernel).
#import "SwitchLocation.h"

#include <objc/runtime.h>
#include <os/log.h>
#include <stdlib.h>
#include <string.h>

static NSError *switch_location_error(NSString *reason)
{
    return [NSError errorWithDomain:@"com.brunostjohn.switch.location"
                               code:1
                           userInfo:@{NSLocalizedDescriptionKey : reason}];
}

static NS_RETURNS_RETAINED id switch_init_in_silo(__attribute__((ns_consumed)) id self, SEL selector, id silo)
{
    (void)self;
    (void)selector;
    (void)silo;
    return nil;
}

static BOOL switch_matches_init_in_silo(Method method)
{
    if (method_getNumberOfArguments(method) != 3)
        return NO;
    char *ret = method_copyReturnType(method);
    char *arg0 = method_copyArgumentType(method, 0);
    char *arg1 = method_copyArgumentType(method, 1);
    char *arg2 = method_copyArgumentType(method, 2);
    BOOL ok = ret && arg0 && arg1 && arg2 && !strcmp(ret, "@") && !strcmp(arg0, "@") && !strcmp(arg1, ":") &&
              !strcmp(arg2, "@");
    free(ret);
    free(arg0);
    free(arg1);
    free(arg2);
    return ok;
}

BOOL switch_location_activate_class(Class signer, NSError **error)
{
    if (!signer)
        return YES;
    SEL selector = sel_registerName("initInSilo:");
    Method method = class_getInstanceMethod(signer, selector);
    if (!method)
        return YES;
    Class superclass = class_getSuperclass(signer);
    if (superclass && method == class_getInstanceMethod(superclass, selector))
        return YES;
    if (!switch_matches_init_in_silo(method)) {
        if (error)
            *error = switch_location_error(@"Unexpected -[CLMescalSigner initInSilo:] ABI");
        return NO;
    }
    class_replaceMethod(signer, selector, (IMP)switch_init_in_silo, method_getTypeEncoding(method));
    return YES;
}

BOOL switch_location_activate(NSError **error)
{
    return switch_location_activate_class(objc_getClass("CLMescalSigner"), error);
}

#if !SWITCH_LOCATION_TEST
__attribute__((constructor)) static void switch_location_start(void)
{
    const char *name = getprogname();
    if (!name || strcmp(name, "locationd") != 0)
        return;
    @autoreleasepool {
        NSError *error = nil;
        if (!switch_location_activate(&error)) {
            os_log_error(OS_LOG_DEFAULT, "SwitchLocation: %{public}@", error);
        }
    }
}
#endif
