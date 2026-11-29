// SPDX-License-Identifier: BSD-2-Clause-Patent
#if !SWITCH_APPLEID_TEST && SWITCH_DEBUG
#import <Foundation/Foundation.h>
#include <mach-o/dyld.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <os/lock.h>
#include <os/log.h>
#include <stdlib.h>
#include <string.h>

static os_unfair_lock switch_ams_trace_lock = OS_UNFAIR_LOCK_INIT;
static bool switch_ams_trace_active;
static const char *switch_ams_proc = "";

static IMP switch_orig_local_resume;
static IMP switch_orig_did_receive_data;
static IMP switch_orig_did_complete;
static IMP switch_orig_mescal_sign;
static IMP switch_orig_mescal_sig_data;
static IMP switch_orig_mescal_sig_req;
static IMP switch_orig_sss_sig;
static IMP switch_orig_sss_headers;
static BOOL switch_logged_defaults;

static BOOL switch_ams_url_interesting(NSString *url)
{
    if (![url isKindOfClass:NSString.class])
        return NO;
    return [url containsString:@"apiToken"] || [url containsString:@"auth.itunes.apple.com"] ||
           [url containsString:@"signSapSetup"] || [url containsString:@"setupCert"] ||
           [url containsString:@"amp-api-edge.apps.apple.com"];
}

static NSString *switch_ams_url_summary(NSURL *url)
{
    if (![url isKindOfClass:NSURL.class])
        return @"(nil)";
    NSString *host = url.host ?: @"";
    NSString *path = url.path ?: @"";
    NSString *query = url.query;
    if (query.length > 0) {
        return [NSString stringWithFormat:@"https://%@%@?(qlen=%lu)", host, path, (unsigned long)query.length];
    }
    return [NSString stringWithFormat:@"https://%@%@", host, path];
}

static BOOL switch_ams_header_is_secret(NSString *name)
{
    NSString *lower = name.lowercaseString;
    return [lower isEqualToString:@"authorization"] || [lower isEqualToString:@"cookie"] ||
           [lower isEqualToString:@"set-cookie"] || [lower isEqualToString:@"x-token"] ||
           [lower isEqualToString:@"x-apple-actionsignature"] || [lower hasPrefix:@"x-apple-i-md"] ||
           [lower hasPrefix:@"x-apple-md"] || [lower containsString:@"token"] || [lower containsString:@"password"] ||
           [lower containsString:@"signature"];
}

static NSString *switch_ams_format_headers(NSDictionary *headers)
{
    if (![headers isKindOfClass:NSDictionary.class] || headers.count == 0)
        return @"(none)";
    NSMutableArray<NSString *> *parts = [NSMutableArray arrayWithCapacity:headers.count];
    NSArray *keys = [headers.allKeys sortedArrayUsingComparator:^NSComparisonResult(id a, id b) {
        return [[a description] caseInsensitiveCompare:[b description]];
    }];
    for (id keyObj in keys) {
        NSString *key = [keyObj description];
        NSString *val = [[headers objectForKey:keyObj] description] ?: @"";
        if (switch_ams_header_is_secret(key)) {
            [parts addObject:[NSString stringWithFormat:@"%@=<len=%lu>", key, (unsigned long)val.length]];
        } else {
            NSString *clipped = val.length > 96 ? [[val substringToIndex:96] stringByAppendingString:@"..."] : val;
            [parts addObject:[NSString stringWithFormat:@"%@=%@", key, clipped]];
        }
    }
    return [parts componentsJoinedByString:@" | "];
}

static NSString *switch_ams_sanitize_body(NSData *data)
{
    if (![data isKindOfClass:NSData.class] || data.length == 0)
        return @"(empty)";
    NSUInteger n = data.length > 512 ? 512 : data.length;
    const uint8_t *bytes = static_cast<const uint8_t *>(data.bytes);
    NSMutableString *out = [NSMutableString stringWithCapacity:n];
    for (NSUInteger i = 0; i < n; ++i) {
        uint8_t c = bytes[i];
        if (c >= 0x20 && c < 0x7f) {
            [out appendFormat:@"%c", static_cast<char>(c)];
        } else if (c == '\n' || c == '\r' || c == '\t') {
            [out appendString:@" "];
        } else {
            [out appendFormat:@"\\x%02x", c];
        }
    }
    if ([out containsString:@"passwordToken"] || [out containsString:@"\"token\""]) {
        return [NSString stringWithFormat:@"(redacted-token-body len=%lu)", (unsigned long)data.length];
    }
    return out;
}

static void switch_ams_log_defaults_once(void)
{
    if (switch_logged_defaults)
        return;
    os_unfair_lock_lock(&switch_ams_trace_lock);
    if (!switch_logged_defaults) {
        Class defaults = objc_getClass("AMSDefaults");
        SEL remoteSel = sel_registerName("enableRemoteSecuritySigning");
        if (defaults && [defaults respondsToSelector:remoteSel]) {
            BOOL enabled = reinterpret_cast<BOOL (*)(id, SEL)>(objc_msgSend)(defaults, remoteSel);
            switch_logged_defaults = YES;
            os_log(OS_LOG_DEFAULT, "SwitchAMS[%{public}s]: AMSDefaults.enableRemoteSecuritySigning=%d", switch_ams_proc,
                   enabled ? 1 : 0);
        }
    }
    os_unfair_lock_unlock(&switch_ams_trace_lock);
}

static void switch_ams_local_resume(id self, SEL selector)
{
    auto original = reinterpret_cast<void (*)(id, SEL)>(switch_orig_local_resume);
    if (switch_ams_trace_active && [self isKindOfClass:NSURLSessionTask.class]) {
        NSURLRequest *req = static_cast<NSURLSessionTask *>(self).currentRequest;
        NSString *abs = req.URL.absoluteString;
        if (switch_ams_url_interesting(abs)) {
            switch_ams_log_defaults_once();
            os_log(OS_LOG_DEFAULT, "SwitchAMS[%{public}s]: REQ %{public}@ %{public}@ body=%lu headers=[%{public}@]",
                   switch_ams_proc, req.HTTPMethod ?: @"?", switch_ams_url_summary(req.URL),
                   (unsigned long)req.HTTPBody.length, switch_ams_format_headers(req.allHTTPHeaderFields));
        }
    }
    original(self, selector);
}

static void switch_ams_did_receive_data(id self, SEL selector, id session, id dataTask, id data)
{
    auto original = reinterpret_cast<void (*)(id, SEL, id, id, id)>(switch_orig_did_receive_data);
    if (switch_ams_trace_active && [dataTask isKindOfClass:NSURLSessionTask.class]) {
        NSURLSessionTask *task = static_cast<NSURLSessionTask *>(dataTask);
        NSString *abs = task.currentRequest.URL.absoluteString ?: task.originalRequest.URL.absoluteString;
        if (switch_ams_url_interesting(abs)) {
            NSData *bytes = [data isKindOfClass:NSData.class] ? static_cast<NSData *>(data) : nil;
            os_log(OS_LOG_DEFAULT, "SwitchAMS[%{public}s]: DATA %{public}@ len=%lu body=%{public}@", switch_ams_proc,
                   switch_ams_url_summary(task.currentRequest.URL ?: task.originalRequest.URL),
                   (unsigned long)bytes.length, switch_ams_sanitize_body(bytes));
        }
    }
    original(self, selector, session, dataTask, data);
}

static void switch_ams_did_complete(id self, SEL selector, id session, id taskObj, id error)
{
    auto original = reinterpret_cast<void (*)(id, SEL, id, id, id)>(switch_orig_did_complete);
    if (switch_ams_trace_active && [taskObj isKindOfClass:NSURLSessionTask.class]) {
        NSURLSessionTask *task = static_cast<NSURLSessionTask *>(taskObj);
        NSString *abs = task.currentRequest.URL.absoluteString ?: task.originalRequest.URL.absoluteString;
        if (switch_ams_url_interesting(abs)) {
            long status = 0;
            NSString *respHeaders = @"(none)";
            if ([task.response isKindOfClass:NSHTTPURLResponse.class]) {
                NSHTTPURLResponse *http = static_cast<NSHTTPURLResponse *>(task.response);
                status = static_cast<long>(http.statusCode);
                respHeaders = switch_ams_format_headers(http.allHeaderFields);
            }
            os_log(OS_LOG_DEFAULT,
                   "SwitchAMS[%{public}s]: RESP %{public}@ status=%ld err=%{public}@ headers=[%{public}@]",
                   switch_ams_proc, switch_ams_url_summary(task.currentRequest.URL ?: task.originalRequest.URL), status,
                   error ? [error description] : @"(nil)", respHeaders);
        }
    }
    original(self, selector, session, taskObj, error);
}

static id switch_ams_mescal_sign(id self, SEL selector, id data, id bag, NSError *__autoreleasing *error)
{
    auto original = reinterpret_cast<id (*)(id, SEL, id, id, NSError *__autoreleasing *)>(switch_orig_mescal_sign);
    NSError *__autoreleasing localErr = nil;
    id result = original(self, selector, data, bag, error ? error : &localErr);
    NSError *err = error ? *error : localErr;
    NSUInteger inLen = [data isKindOfClass:NSData.class] ? [static_cast<NSData *>(data) length] : 0;
    NSUInteger outLen = [result isKindOfClass:NSData.class] ? [static_cast<NSData *>(result) length] : 0;
    os_log(OS_LOG_DEFAULT, "SwitchAMS[%{public}s]: AMSMescalSession.signData in=%lu -> out=%lu err=%{public}@",
           switch_ams_proc, (unsigned long)inLen, (unsigned long)outLen, err ? [err description] : @"(nil)");
    return result;
}

static id switch_ams_mescal_sig_data(id self, SEL selector, id data, NSInteger type, id bag,
                                     NSError *__autoreleasing *error)
{
    auto original =
        reinterpret_cast<id (*)(id, SEL, id, NSInteger, id, NSError *__autoreleasing *)>(switch_orig_mescal_sig_data);
    NSError *__autoreleasing localErr = nil;
    id result = original(self, selector, data, type, bag, error ? error : &localErr);
    NSError *err = error ? *error : localErr;
    NSUInteger inLen = [data isKindOfClass:NSData.class] ? [static_cast<NSData *>(data) length] : 0;
    NSUInteger outLen = [result isKindOfClass:NSString.class] ? [static_cast<NSString *>(result) length] : 0;
    os_log(OS_LOG_DEFAULT,
           "SwitchAMS[%{public}s]: AMSMescal.signatureFromData type=%ld in=%lu -> strLen=%lu err=%{public}@",
           switch_ams_proc, (long)type, (unsigned long)inLen, (unsigned long)outLen,
           err ? [err description] : @"(nil)");
    return result;
}

static id switch_ams_mescal_sig_req(id self, SEL selector, id req, NSInteger type, id bag,
                                    NSError *__autoreleasing *error)
{
    auto original =
        reinterpret_cast<id (*)(id, SEL, id, NSInteger, id, NSError *__autoreleasing *)>(switch_orig_mescal_sig_req);
    NSError *__autoreleasing localErr = nil;
    id result = original(self, selector, req, type, bag, error ? error : &localErr);
    NSError *err = error ? *error : localErr;
    NSURL *url = [req isKindOfClass:NSURLRequest.class] ? static_cast<NSURLRequest *>(req).URL : nil;
    NSUInteger outLen = [result isKindOfClass:NSString.class] ? [static_cast<NSString *>(result) length] : 0;
    os_log(
        OS_LOG_DEFAULT,
        "SwitchAMS[%{public}s]: AMSMescal.signatureUsingRequest type=%ld url=%{public}@ -> strLen=%lu err=%{public}@",
        switch_ams_proc, (long)type, switch_ams_url_summary(url), (unsigned long)outLen,
        err ? [err description] : @"(nil)");
    return result;
}

static id switch_ams_sss_sig(id self, SEL selector, id req, id buyParams, id bag)
{
    auto original = reinterpret_cast<id (*)(id, SEL, id, id, id)>(switch_orig_sss_sig);
    NSURL *url = [req isKindOfClass:NSURLRequest.class] ? static_cast<NSURLRequest *>(req).URL : nil;
    os_log(OS_LOG_DEFAULT, "SwitchAMS[%{public}s]: AMSSigningSecurityService.signatureForRequest url=%{public}@",
           switch_ams_proc, switch_ams_url_summary(url));
    return original(self, selector, req, buyParams, bag);
}

static id switch_ams_sss_headers(id self, SEL selector, id req, id buyParams, id bag)
{
    auto original = reinterpret_cast<id (*)(id, SEL, id, id, id)>(switch_orig_sss_headers);
    NSURL *url = [req isKindOfClass:NSURLRequest.class] ? static_cast<NSURLRequest *>(req).URL : nil;
    os_log(OS_LOG_DEFAULT, "SwitchAMS[%{public}s]: AMSSigningSecurityService.headersForRequest url=%{public}@",
           switch_ams_proc, switch_ams_url_summary(url));
    return original(self, selector, req, buyParams, bag);
}

static BOOL switch_ams_type_is_int(const char *type)
{
    return type && (!strcmp(type, "q") || !strcmp(type, "Q") || !strcmp(type, "l") || !strcmp(type, "L"));
}

static BOOL switch_ams_matches(Method method, const char *expectedRet, const char *const *expectedArgs,
                               unsigned argCount)
{
    if (method_getNumberOfArguments(method) != argCount)
        return NO;
    char *ret = method_copyReturnType(method);
    BOOL ok = ret && !strcmp(ret, expectedRet);
    free(ret);
    for (unsigned i = 0; ok && i < argCount; ++i) {
        char *arg = method_copyArgumentType(method, i);
        if (!strcmp(expectedArgs[i], "INT"))
            ok = switch_ams_type_is_int(arg);
        else
            ok = arg && !strcmp(arg, expectedArgs[i]);
        free(arg);
    }
    return ok;
}

static void switch_ams_hook(Class target, const char *selName, const char *ret, const char *const *args,
                            unsigned argCount, IMP replacement, IMP *origSlot)
{
    if (!target || *origSlot)
        return;
    SEL sel = sel_registerName(selName);
    Method m = class_getInstanceMethod(target, sel);
    if (!m)
        return;
    Class super = class_getSuperclass(target);
    if (super && m == class_getInstanceMethod(super, sel))
        return;
    if (!switch_ams_matches(m, ret, args, argCount))
        return;
    *origSlot = method_getImplementation(m);
    class_replaceMethod(target, sel, replacement, method_getTypeEncoding(m));
}

static void switch_ams_trace_apply(void)
{
    @autoreleasepool {
        static const char *const kNoArgs[] = {"@", ":"};
        static const char *const kThreeObjArgs[] = {"@", ":", "@", "@", "@"};
        static const char *const kSignDataArgs[] = {"@", ":", "@", "@", "^@"};
        static const char *const kSigTypeArgs[] = {"@", ":", "@", "INT", "@", "^@"};

        os_unfair_lock_lock(&switch_ams_trace_lock);
        switch_ams_hook(objc_getClass("__NSCFLocalSessionTask"), "resume", "v", kNoArgs, 2,
                        reinterpret_cast<IMP>(switch_ams_local_resume), &switch_orig_local_resume);
        Class amsSession = objc_getClass("AMSURLSession");
        switch_ams_hook(amsSession, "URLSession:dataTask:didReceiveData:", "v", kThreeObjArgs, 5,
                        reinterpret_cast<IMP>(switch_ams_did_receive_data), &switch_orig_did_receive_data);
        switch_ams_hook(amsSession, "URLSession:task:didCompleteWithError:", "v", kThreeObjArgs, 5,
                        reinterpret_cast<IMP>(switch_ams_did_complete), &switch_orig_did_complete);
        switch_ams_hook(objc_getClass("AMSMescalSession"), "signData:bag:error:", "@", kSignDataArgs, 5,
                        reinterpret_cast<IMP>(switch_ams_mescal_sign), &switch_orig_mescal_sign);
        Class mescal = objc_getClass("AMSMescal");
        if (mescal) {
            Class meta = object_getClass(mescal);
            switch_ams_hook(meta, "signatureFromData:type:bag:error:", "@", kSigTypeArgs, 6,
                            reinterpret_cast<IMP>(switch_ams_mescal_sig_data), &switch_orig_mescal_sig_data);
            switch_ams_hook(meta, "signatureUsingRequest:type:bag:error:", "@", kSigTypeArgs, 6,
                            reinterpret_cast<IMP>(switch_ams_mescal_sig_req), &switch_orig_mescal_sig_req);
        }
        Class sss = objc_getClass("AMSSigningSecurityService");
        switch_ams_hook(sss, "signatureForRequest:buyParams:bag:", "@", kThreeObjArgs, 5,
                        reinterpret_cast<IMP>(switch_ams_sss_sig), &switch_orig_sss_sig);
        switch_ams_hook(sss, "headersForRequest:buyParams:bag:", "@", kThreeObjArgs, 5,
                        reinterpret_cast<IMP>(switch_ams_sss_headers), &switch_orig_sss_headers);
        os_unfair_lock_unlock(&switch_ams_trace_lock);
    }
}

static void switch_ams_image_added(const struct mach_header *header, intptr_t slide)
{
    (void)header;
    (void)slide;
    switch_ams_trace_apply();
}

__attribute__((constructor)) static void switch_ams_trace_start(void)
{
    const char *name = getprogname();
    if (!name)
        return;
    if (strcmp(name, "AppStore") != 0 && strcmp(name, "accountsd") != 0)
        return;
    switch_ams_proc = name;
    switch_ams_trace_active = true;
    os_log(OS_LOG_DEFAULT, "SwitchAMS[%{public}s]: trace active pid=%d", switch_ams_proc, getpid());
    _dyld_register_func_for_add_image(switch_ams_image_added);
}
#endif
