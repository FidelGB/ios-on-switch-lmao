// SPDX-License-Identifier: BSD-2-Clause-Patent
#import "../SwitchActivation.h"

#include <cassert>

static int g_fallback_calls;
static int g_device_calls;
static int g_bad_device_calls;

static CFTypeRef fake_mg_copy_answer(CFStringRef key)
{
    ++g_fallback_calls;
    return CFRetain(key);
}

@interface SwitchActivationFixtureDevice : NSObject
- (BOOL)should_hactivate;
@end

@implementation SwitchActivationFixtureDevice

- (BOOL)should_hactivate
{
    ++g_device_calls;
    return NO;
}

@end

@interface SwitchActivationFixtureBadDevice : NSObject
- (NSString *)should_hactivate;
@end

@implementation SwitchActivationFixtureBadDevice

- (NSString *)should_hactivate
{
    ++g_bad_device_calls;
    return @"no";
}

@end

@interface MobileActivationDaemon : NSObject
- (void)getActivationStateWithCompletionBlock:(void (^)(NSDictionary *, NSError *))completion;
@end

@implementation MobileActivationDaemon

- (void)getActivationStateWithCompletionBlock:(void (^)(NSDictionary *, NSError *))completion
{
    if (completion)
        completion(@{@"Value" : @"Activated"}, nil);
}

@end

static int cf_int_value(CFTypeRef value)
{
    assert(value != NULL);
    assert(CFGetTypeID(value) == CFNumberGetTypeID());
    int out = -1;
    assert(CFNumberGetValue(static_cast<CFNumberRef>(value), kCFNumberIntType, &out));
    return out;
}

int main(void)
{
    @autoreleasepool {
        CFTypeRef answer =
            switch_activation_copy_answer(CFSTR("CertificateProductionStatus"), YES, fake_mg_copy_answer);
        assert(cf_int_value(answer) == 0);
        CFRelease(answer);

        answer = switch_activation_copy_answer(CFSTR("EffectiveProductionStatusAp"), YES, fake_mg_copy_answer);
        assert(cf_int_value(answer) == 0);
        CFRelease(answer);

        answer = switch_activation_copy_answer(CFSTR("CertificateSecurityMode"), YES, fake_mg_copy_answer);
        assert(cf_int_value(answer) == 1);
        CFRelease(answer);

        answer = switch_activation_copy_answer(CFSTR("EffectiveSecurityModeSEP"), YES, fake_mg_copy_answer);
        assert(cf_int_value(answer) == 1);
        CFRelease(answer);
        assert(g_fallback_calls == 0);

        answer = switch_activation_copy_answer(CFSTR("CertificateProductionStatus"), NO, fake_mg_copy_answer);
        assert(CFEqual(answer, CFSTR("CertificateProductionStatus")));
        CFRelease(answer);
        assert(g_fallback_calls == 1);

        answer = switch_activation_copy_answer(CFSTR("ProductType"), YES, fake_mg_copy_answer);
        assert(CFEqual(answer, CFSTR("ProductType")));
        CFRelease(answer);
        assert(g_fallback_calls == 2);

        NSError *error = nil;
        assert(switch_activation_activate_class(Nil, &error));
        assert(error == nil);

        assert(!switch_activation_activate_class([SwitchActivationFixtureBadDevice class], &error));
        assert(error != nil);
        SwitchActivationFixtureBadDevice *badDevice = [[SwitchActivationFixtureBadDevice alloc] init];
        assert([[badDevice should_hactivate] isEqualToString:@"no"]);
        assert(g_bad_device_calls == 1);

        error = nil;
        assert(switch_activation_activate_class([SwitchActivationFixtureDevice class], &error));
        assert(error == nil);

        SwitchActivationFixtureDevice *device = [[SwitchActivationFixtureDevice alloc] init];
        assert([device should_hactivate] == YES);
        assert(g_device_calls == 0);

        error = nil;
        assert(switch_activation_activate(&error));
        assert(error == nil);
        MobileActivationDaemon *daemon = [[MobileActivationDaemon alloc] init];
        __block NSDictionary *seenDict = nil;
        __block NSError *seenError = [NSError errorWithDomain:@"sentinel" code:1 userInfo:nil];
        [daemon getActivationStateWithCompletionBlock:^(NSDictionary *reply, NSError *err) {
            seenDict = reply;
            seenError = err;
        }];
        assert([seenDict isKindOfClass:NSDictionary.class]);
        assert([seenDict[@"Value"] isEqualToString:@"Activated"]);
        assert(seenError == nil);
    }
    return 0;
}
