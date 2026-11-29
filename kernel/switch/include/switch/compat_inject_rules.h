// SPDX-License-Identifier: GPL-2.0-only
#ifndef SWITCH_COMPAT_INJECT_RULES_H
#define SWITCH_COMPAT_INJECT_RULES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define SWITCH_P_LCOMPAT                   0x02000000u
#define SWITCH_COMPAT_LOCATION_LIBRARY     "/usr/lib/libSwitchLocation.dylib"
#define SWITCH_COMPAT_ACTIVATION_LIBRARY   "/usr/lib/libSwitchActivation.dylib"
#define SWITCH_COMPAT_APPLEID_LIBRARY      "/usr/lib/libSwitchAppleID.dylib"
#define SWITCH_COMPAT_PRETRANSLATED_PREFIX "/private/var/Switch/pretranslated"

static inline bool switch_compat_is_appstore_container(const char *path)
{
    static const char *const roots[] = {
        "/private/var/containers/Bundle/Application/",
        "/var/containers/Bundle/Application/",
    };
    static const char suffix[] = "/AppStore.app/AppStore";
    if (!path)
        return false;
    for (size_t i = 0; i < sizeof(roots) / sizeof(roots[0]); ++i) {
        const size_t root_len = strlen(roots[i]);
        if (strncmp(path, roots[i], root_len))
            continue;
        const char *uuid = path + root_len;
        const char *slash = strchr(uuid, '/');
        if (!slash || slash == uuid)
            return false;
        const size_t uuid_len = (size_t)(slash - uuid);
        if ((uuid_len == 1 && uuid[0] == '.') || (uuid_len == 2 && !memcmp(uuid, "..", 2)))
            return false;
        return !strcmp(slash, suffix);
    }
    return false;
}

static inline const char *switch_compat_library_for_path(const char *path, bool location_disabled,
                                                         bool appleid_disabled)
{
    if (!path || path[0] != '/')
        return NULL;
    const size_t pretranslated_len = sizeof(SWITCH_COMPAT_PRETRANSLATED_PREFIX) - 1;
    if (!strncmp(path, SWITCH_COMPAT_PRETRANSLATED_PREFIX, pretranslated_len) && path[pretranslated_len] == '/') {
        path += pretranslated_len;
    }
    if (!location_disabled && !strcmp(path, "/usr/libexec/locationd")) {
        return SWITCH_COMPAT_LOCATION_LIBRARY;
    }
    if (appleid_disabled)
        return NULL;
#if defined(DEVELOPMENT) || defined(DEBUG)
    if (!strcmp(path, "/usr/libexec/adid") || !strcmp(path, "/usr/sbin/fairplayd.A2"))
        return SWITCH_COMPAT_APPLEID_LIBRARY;
#endif
    if (!strcmp(path, "/usr/libexec/mobileactivationd")) {
        return SWITCH_COMPAT_ACTIVATION_LIBRARY;
    }
    static const char *const appleid_paths[] = {
        "/System/Library/PrivateFrameworks/AuthKit.framework/akd",
        "/System/Library/Frameworks/Accounts.framework/accountsd",
        "/System/Library/PrivateFrameworks/AppStoreDaemon.framework/Support/appstored",
        "/System/Library/PrivateFrameworks/iTunesStore.framework/Support/itunesstored",
        "/System/Library/PrivateFrameworks/AppleMediaServices.framework/amsaccountsd",
        "/Applications/AppStore.app/AppStore",
    };
    for (size_t i = 0; i < sizeof(appleid_paths) / sizeof(appleid_paths[0]); ++i) {
        if (!strcmp(path, appleid_paths[i]))
            return SWITCH_COMPAT_APPLEID_LIBRARY;
    }
    return switch_compat_is_appstore_container(path) ? SWITCH_COMPAT_APPLEID_LIBRARY : NULL;
}

#endif
