/* SPDX-License-Identifier: MIT */
/*
 * kern_minimac_policy.h -- Pure-integer (FP_ARITH=0), lock-free atomic policy,
 * TeamID extraction, mobileassetd spam deflection, and Wave-57 third-party
 * App Store stock iOS parity predicates.
 *
 * Adapted from GIT-LINCC/nx789j-hakios-ios26 MiniSandboxPolicyCore.h for
 * Redmi K90 (annibale, XNU-12377) and split from kern_minimac_parity.inc to
 * keep every source file under 1200 lines.
 */
#ifndef _SECURITY_KERN_MINIMAC_POLICY_H_
#define _SECURITY_KERN_MINIMAC_POLICY_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__clang__) || defined(__GNUC__)
#define RW_MSBX_INLINE static inline __attribute__((unused))
#else
#define RW_MSBX_INLINE static inline
#endif

#define RW_MSBX_FWRITE                  0x0002
#define RW_MSBX_VWRITE                  0x0080

#define RW_MSBX_AF_INET                 2u
#define RW_MSBX_AF_INET6                30u

#define RW_MSBX_CONSOLE_RDEV            0u

#define RW_MSBX_BOOTARGS_SYSCTL         "kern.bootargs"
#define RW_MSBX_EXEC_INJECT_SYSCTL      "kern.exec_inject"

#define RW_MSBX_CS_ADHOC                0x00000002u

#define RW_MSBX_VALCAT_INVALID          0u
#define RW_MSBX_VALCAT_PLATFORM         1u
#define RW_MSBX_VALCAT_APP_STORE        4u

#define RW_MSBX_MAX_TEAMID_LEN          64u

#define RW_MSBX_APP_BUNDLE_PREFIX_PRIV  "/private/var/containers/Bundle/Application/"
#define RW_MSBX_APP_BUNDLE_PREFIX       "/var/containers/Bundle/Application/"

#define RW_MSBX_SB_LOG_MAX              32u
#define RW_MSBX_PRIV_SEEN_MAX           32u

#define RW_MSBX_KNOWN_SYSCALL_MASK ( \
	(1ULL << 1)  | (1ULL << 2)  | (1ULL << 4)  | (1ULL << 5)  | \
	(1ULL << 6)  | (1ULL << 7)  | (1ULL << 12) | (1ULL << 15) | \
	(1ULL << 16) | (1ULL << 22) | (1ULL << 28))

struct RwMiniSandboxState {
	uint64_t seenSyscallMask;
	uint64_t sbIssueOk;
	uint64_t sbConsumeOk;
	uint64_t sbErrCount;
	uint64_t img4ConsoleDenied;
	uint64_t img4BootargsDenied;
	uint64_t appNoPlatformCount;
	uint64_t appValCatCount;
	uint64_t teamidSynthCount;
	uint64_t jbHideCount;
	uint64_t jbForkDenyCount;
	uint64_t jbWriteDenyCount;
	uint64_t jbPortDenyCount;
	uint64_t jbSysctlDenyCount;
	uint64_t jbReaddirDenyCount;
	uint64_t jbMountHideCount;
	uint64_t jbProcInfoDenyCount;
	uint64_t jbAmfiParityCount;
	uint64_t jbIokitDenyCount;
	uint32_t sbErrLogged;
	uint32_t sbVerboseLogged;
	uint32_t privSeenCount;
	int32_t  privSeen[RW_MSBX_PRIV_SEEN_MAX];
};

RW_MSBX_INLINE void
rw_msbx_state_init(struct RwMiniSandboxState *st)
{
	if (st == NULL) {
		return;
	}
	memset(st, 0, sizeof(*st));
}

RW_MSBX_INLINE bool
rw_msbx_is_img4_console_spam_proc(const char *p_comm, const char *p_name)
{
	if (p_comm != NULL && strcmp(p_comm, "mobileassetd") == 0) {
		return true;
	}
	if (p_name != NULL && strcmp(p_name, "mobileassetd") == 0) {
		return true;
	}
	return false;
}

RW_MSBX_INLINE bool
rw_msbx_should_deny_console_open(struct RwMiniSandboxState *st, bool isChr,
    uint32_t specRdev, int accMode, const char *p_comm, const char *p_name,
    uint32_t verboseDebug)
{
	if (verboseDebug != 0u) {
		return false;
	}
	if (!isChr || (accMode & RW_MSBX_FWRITE) == 0 || specRdev != RW_MSBX_CONSOLE_RDEV) {
		return false;
	}
	if (!rw_msbx_is_img4_console_spam_proc(p_comm, p_name)) {
		return false;
	}
	if (st != NULL) {
		(void)__atomic_add_fetch(&st->img4ConsoleDenied, 1ULL, __ATOMIC_RELAXED);
	}
	return true;
}

RW_MSBX_INLINE bool
rw_msbx_should_deny_bootargs_sysctl(struct RwMiniSandboxState *st,
    const char *namestring, bool isWrite, const char *p_comm,
    const char *p_name, uint32_t verboseDebug)
{
	if (verboseDebug != 0u || isWrite || namestring == NULL) {
		return false;
	}
	if (namestring[0] != 'k' || strcmp(namestring, RW_MSBX_BOOTARGS_SYSCTL) != 0) {
		return false;
	}
	if (!rw_msbx_is_img4_console_spam_proc(p_comm, p_name)) {
		return false;
	}
	if (st != NULL) {
		(void)__atomic_add_fetch(&st->img4BootargsDenied, 1ULL, __ATOMIC_RELAXED);
	}
	return true;
}

RW_MSBX_INLINE bool
rw_msbx_record_syscall_first_seen(struct RwMiniSandboxState *st, int call,
    uint32_t verboseDebug)
{
	if (st == NULL || call < 0 || call >= 64) {
		return false;
	}
	uint64_t bit = 1ULL << (unsigned int)call;
	uint64_t prev = __atomic_fetch_or(&st->seenSyscallMask, bit, __ATOMIC_RELAXED);
	if ((prev & bit) != 0ULL) {
		return false;
	}
	if (verboseDebug != 0u) {
		return true;
	}
	return (RW_MSBX_KNOWN_SYSCALL_MASK & bit) == 0ULL;
}

RW_MSBX_INLINE bool
rw_msbx_record_priv_refused(struct RwMiniSandboxState *st, int32_t priv)
{
	if (st == NULL || priv == 0) {
		return false;
	}
	uint32_t cnt = __atomic_load_n(&st->privSeenCount, __ATOMIC_ACQUIRE);
	if (cnt > RW_MSBX_PRIV_SEEN_MAX) {
		cnt = RW_MSBX_PRIV_SEEN_MAX;
	}
	for (uint32_t i = 0u; i < cnt; i++) {
		if (__atomic_load_n(&st->privSeen[i], __ATOMIC_ACQUIRE) == priv) {
			return false;
		}
	}
	for (uint32_t i = 0u; i < RW_MSBX_PRIV_SEEN_MAX; i++) {
		int32_t expected = 0;
		int32_t cur = __atomic_load_n(&st->privSeen[i], __ATOMIC_ACQUIRE);
		if (cur == priv) {
			return false;
		}
		if (cur == 0 && __atomic_compare_exchange_n(&st->privSeen[i], &expected, priv,
		    false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
			uint32_t want = i + 1u;
			uint32_t oldCnt = __atomic_load_n(&st->privSeenCount, __ATOMIC_RELAXED);
			while (oldCnt < want && !__atomic_compare_exchange_n(&st->privSeenCount,
			    &oldCnt, want, true, __ATOMIC_RELEASE, __ATOMIC_RELAXED)) {
			}
			return true;
		}
		if (expected == priv) {
			return false;
		}
	}
	return false;
}

RW_MSBX_INLINE unsigned char
rw_msbx_ascii_tolower(unsigned char c)
{
	return (c >= 'A' && c <= 'Z') ? (unsigned char)(c + ('a' - 'A')) : c;
}

RW_MSBX_INLINE bool
rw_msbx_seg_ieq(const char *seg, size_t seg_len, const char *lit, size_t lit_len)
{
	if (seg_len != lit_len) {
		return false;
	}
	for (size_t i = 0u; i < lit_len; i++) {
		if (rw_msbx_ascii_tolower((unsigned char)seg[i]) !=
		    rw_msbx_ascii_tolower((unsigned char)lit[i])) {
			return false;
		}
	}
	return true;
}

RW_MSBX_INLINE bool
rw_msbx_is_thirdparty_app_bundle_path(const char *path)
{
	if (path == NULL) {
		return false;
	}
	while (path[0] == '/' && path[1] == '/') {
		path++;
	}
	if (strncmp(path, RW_MSBX_APP_BUNDLE_PREFIX_PRIV,
	    sizeof(RW_MSBX_APP_BUNDLE_PREFIX_PRIV) - 1u) == 0) {
		return true;
	}
	if (strncmp(path, RW_MSBX_APP_BUNDLE_PREFIX,
	    sizeof(RW_MSBX_APP_BUNDLE_PREFIX) - 1u) == 0) {
		return true;
	}
	return false;
}

/*
 * Known jailbreak managers and system tools installed under
 * /Bundle/Application/<UUID>/<Tool>.app/ must not be tagged as App Store
 * binaries so hakios_hide_jb_apps does not hide /var/jb or block fork/write
 * on the managers themselves.
 */
RW_MSBX_INLINE bool
rw_msbx_is_jb_tool_bundle_path(const char *path)
{
	if (path == NULL) {
		return false;
	}
	while (path[0] == '/' && path[1] == '/') {
		path++;
	}
	const char *rest = NULL;
	if (strncmp(path, RW_MSBX_APP_BUNDLE_PREFIX_PRIV,
	    sizeof(RW_MSBX_APP_BUNDLE_PREFIX_PRIV) - 1u) == 0) {
		rest = path + (sizeof(RW_MSBX_APP_BUNDLE_PREFIX_PRIV) - 1u);
	} else if (strncmp(path, RW_MSBX_APP_BUNDLE_PREFIX,
	    sizeof(RW_MSBX_APP_BUNDLE_PREFIX) - 1u) == 0) {
		rest = path + (sizeof(RW_MSBX_APP_BUNDLE_PREFIX) - 1u);
	} else {
		return false;
	}
	while (*rest == '/') {
		rest++;
	}
	const char *uuid_end = strchr(rest, '/');
	if (uuid_end == NULL || uuid_end == rest) {
		return false;
	}
	const char *bundle = uuid_end + 1u;
	while (*bundle == '/') {
		bundle++;
	}
	const char *bundle_end = strchr(bundle, '/');
	if (bundle_end == NULL || bundle_end == bundle) {
		return false;
	}
	size_t blen = (size_t)(bundle_end - bundle);
	static const char *const jb_bundles[] = {
		"irisin.app",
		"Sileo.app",
		"TrollStore.app",
		"Filza.app",
		"Zebra.app",
		"Cydia.app",
		"NewTerm.app",
		"AnnibaleControl.app",
	};
	for (size_t i = 0u; i < sizeof(jb_bundles) / sizeof(jb_bundles[0]); i++) {
		if (rw_msbx_seg_ieq(bundle, blen, jb_bundles[i], strlen(jb_bundles[i]))) {
			return true;
		}
	}
	return false;
}

RW_MSBX_INLINE bool
rw_msbx_should_grant_platform_binary(struct RwMiniSandboxState *st,
    uint32_t cs_flags, const char *vnode_path, bool has_platform_app_ent,
    uint32_t appNoPlatform)
{
	if ((cs_flags & RW_MSBX_CS_ADHOC) == 0u) {
		return false;
	}
	if (has_platform_app_ent) {
		return true;
	}
	if (appNoPlatform != 0u && rw_msbx_is_thirdparty_app_bundle_path(vnode_path)) {
		if (st != NULL) {
			(void)__atomic_add_fetch(&st->appNoPlatformCount, 1ULL, __ATOMIC_RELAXED);
		}
		return false;
	}
	return true;
}

RW_MSBX_INLINE uint32_t
rw_msbx_choose_validation_category_ex(struct RwMiniSandboxState *st,
    bool isPlatformBinary, const char *vnode_path, bool isJbToolExempt)
{
	if (isPlatformBinary) {
		return RW_MSBX_VALCAT_PLATFORM;
	}
	if (isJbToolExempt || rw_msbx_is_jb_tool_bundle_path(vnode_path)) {
		return RW_MSBX_VALCAT_INVALID;
	}
	if (rw_msbx_is_thirdparty_app_bundle_path(vnode_path)) {
		if (st != NULL) {
			(void)__atomic_add_fetch(&st->appValCatCount, 1ULL, __ATOMIC_RELAXED);
		}
		return RW_MSBX_VALCAT_APP_STORE;
	}
	return RW_MSBX_VALCAT_INVALID;
}

RW_MSBX_INLINE uint32_t
rw_msbx_choose_validation_category(struct RwMiniSandboxState *st,
    bool isPlatformBinary, const char *vnode_path)
{
	return rw_msbx_choose_validation_category_ex(st, isPlatformBinary,
	    vnode_path, false);
}

RW_MSBX_INLINE bool
rw_msbx_is_valid_teamid(const char *s, size_t len)
{
	if (s == NULL || len == 0u || len >= RW_MSBX_MAX_TEAMID_LEN) {
		return false;
	}
	for (size_t i = 0u; i < len; i++) {
		unsigned char c = (unsigned char)s[i];
		bool ok = (c >= '0' && c <= '9') ||
		    (c >= 'A' && c <= 'Z') ||
		    (c >= 'a' && c <= 'z');
		if (!ok) {
			return false;
		}
	}
	return true;
}

RW_MSBX_INLINE bool
rw_msbx_extract_teamid_from_entitlements(struct RwMiniSandboxState *st,
    const char *team_ent, const char *app_id_ent, char *out_buf, size_t out_size)
{
	if (out_buf == NULL || out_size < 2u) {
		return false;
	}
	out_buf[0] = '\0';

	if (team_ent != NULL) {
		size_t tlen = strlen(team_ent);
		if (tlen < out_size && rw_msbx_is_valid_teamid(team_ent, tlen)) {
			memcpy(out_buf, team_ent, tlen);
			out_buf[tlen] = '\0';
			if (st != NULL) {
				(void)__atomic_add_fetch(&st->teamidSynthCount, 1ULL, __ATOMIC_RELAXED);
			}
			return true;
		}
	}

	if (app_id_ent != NULL) {
		const char *dot = strchr(app_id_ent, '.');
		if (dot != NULL && dot[1] != '\0') {
			size_t plen = (size_t)(dot - app_id_ent);
			if (plen == 10u && plen < out_size) {
				bool upper_alnum = true;
				for (size_t i = 0u; i < plen; i++) {
					unsigned char c = (unsigned char)app_id_ent[i];
					if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z'))) {
						upper_alnum = false;
						break;
					}
				}
				if (upper_alnum) {
					memcpy(out_buf, app_id_ent, plen);
					out_buf[plen] = '\0';
					if (st != NULL) {
						(void)__atomic_add_fetch(&st->teamidSynthCount, 1ULL, __ATOMIC_RELAXED);
					}
					return true;
				}
			}
		}
	}

	return false;
}

RW_MSBX_INLINE const char *
rw_msbx_skip_extra_slashes(const char *path)
{
	while (path[0] == '/' && path[1] == '/') {
		path++;
	}
	return path;
}

RW_MSBX_INLINE bool
rw_msbx_path_eq_or_under(const char *path, const char *prefix, size_t plen)
{
	if (strncmp(path, prefix, plen) != 0) {
		return false;
	}
	return path[plen] == '\0' || path[plen] == '/';
}

RW_MSBX_INLINE bool
rw_msbx_path_is_direct_child(const char *path, const char *dir, size_t dlen)
{
	if (strncmp(path, dir, dlen) != 0 || path[dlen] != '/') {
		return false;
	}
	const char *rest = path + dlen + 1u;
	while (*rest == '/') {
		rest++;
	}
	if (*rest == '\0') {
		return false;
	}
	const char *slash = strchr(rest, '/');
	if (slash == NULL) {
		return true;
	}
	while (*slash == '/') {
		slash++;
	}
	return *slash == '\0';
}

/*
 * Match jailbreak/package-manager/sideload/non-stock leaf names while
 * strictly preserving GPU shader caches (AnnibaleMetal, RedwoodMetal,
 * com.annibale.metal-cache, org.unixnu.metal).
 */
RW_MSBX_INLINE bool
rw_msbx_is_jb_leaf_name(const char *leaf)
{
	if (leaf == NULL || leaf[0] == '\0') {
		return false;
	}
	if (rw_msbx_path_eq_or_under(leaf, "AnnibaleMetal", 13u) ||
	    rw_msbx_path_eq_or_under(leaf, "RedwoodMetal", 12u) ||
	    rw_msbx_path_eq_or_under(leaf, "com.annibale.metal-cache", 24u) ||
	    rw_msbx_path_eq_or_under(leaf, "com.redwood.turnip-cache", 24u) ||
	    rw_msbx_path_eq_or_under(leaf, "org.unixnu.metal", 16u)) {
		return false;
	}
	return strncmp(leaf, "org.coolstar.", 13u) == 0 ||
	    strncmp(leaf, "com.opa334.", 11u) == 0 ||
	    strncmp(leaf, "com.saurik.", 11u) == 0 ||
	    strncmp(leaf, "xyz.willy.", 10u) == 0 ||
	    strncmp(leaf, "com.tigisoftware.", 17u) == 0 ||
	    strncmp(leaf, "ws.hbang.", 9u) == 0 ||
	    strncmp(leaf, "com.ellekit.", 12u) == 0 ||
	    strncmp(leaf, "org.ellekit.", 12u) == 0 ||
	    strncmp(leaf, "com.ex.substitute", 17u) == 0 ||
	    strncmp(leaf, "com.roothide.", 13u) == 0 ||
	    strncmp(leaf, "com.palera1n.", 13u) == 0 ||
	    strncmp(leaf, "science.xnu.undecimus", 21u) == 0 ||
	    strncmp(leaf, "com.electrateam.", 16u) == 0 ||
	    strncmp(leaf, "org.taurine.", 12u) == 0 ||
	    strncmp(leaf, "com.rileytestut.", 16u) == 0 ||
	    strncmp(leaf, "com.SideStore.", 14u) == 0 ||
	    strncmp(leaf, "com.redwood.", 12u) == 0 ||
	    strncmp(leaf, "redwood-", 8u) == 0 ||
	    strncmp(leaf, "com.annibale.", 13u) == 0 ||
	    strncmp(leaf, "annibale-", 9u) == 0 ||
	    strncmp(leaf, "Sileo", 5u) == 0 ||
	    strncmp(leaf, "Cydia", 5u) == 0 ||
	    strncmp(leaf, "Zebra", 5u) == 0 ||
	    strncmp(leaf, "Filza", 5u) == 0 ||
	    strncmp(leaf, "Dopamine", 8u) == 0 ||
	    strncmp(leaf, "TrollStore", 10u) == 0 ||
	    strncmp(leaf, "RootHide", 8u) == 0 ||
	    strncmp(leaf, "Serotonin", 9u) == 0;
}

RW_MSBX_INLINE bool
rw_msbx_is_jb_mobile_library_path(const char *path)
{
	const char *sub = NULL;
	if (strncmp(path, "/private/var/mobile/Library/", 28u) == 0) {
		sub = path + 28u;
	} else if (strncmp(path, "/var/mobile/Library/", 20u) == 0) {
		sub = path + 20u;
	} else {
		return false;
	}
	while (*sub == '/') {
		sub++;
	}
	const char *leaf = NULL;
	if (strncmp(sub, "HTTPStorages/", 13u) == 0) {
		leaf = sub + 13u;
	} else if (strncmp(sub, "Caches/", 7u) == 0) {
		leaf = sub + 7u;
	} else if (strncmp(sub, "Preferences/", 12u) == 0) {
		leaf = sub + 12u;
	} else if (strncmp(sub, "Saved Application State/", 24u) == 0) {
		leaf = sub + 24u;
	} else if (strncmp(sub, "SplashBoard/Snapshots/", 22u) == 0) {
		leaf = sub + 22u;
	} else if (strncmp(sub, "Application Support/", 20u) == 0) {
		leaf = sub + 20u;
	} else if (strncmp(sub, "Cookies/", 8u) == 0) {
		leaf = sub + 8u;
	} else if (strncmp(sub, "WebKit/", 7u) == 0) {
		leaf = sub + 7u;
	} else {
		return false;
	}
	while (*leaf == '/') {
		leaf++;
	}
	return rw_msbx_is_jb_leaf_name(leaf);
}

/*
 * Hide jailbreak/bootstrap/management paths strictly from App Store apps.
 * Preserves /annibale/lib, /redwood/lib, /usr/lib, /System, /var/containers,
 * /var/mobile, and /private/var/hakios_fonts.
 */
RW_MSBX_INLINE bool
rw_msbx_is_jb_hidden_path(const char *path)
{
	if (path == NULL || path[0] != '/') {
		return false;
	}
	path = rw_msbx_skip_extra_slashes(path);
	switch (path[1]) {
	case 'v':
		return rw_msbx_is_jb_mobile_library_path(path) ||
		    rw_msbx_path_eq_or_under(path, "/var/jb", 7u) ||
		    rw_msbx_path_eq_or_under(path, "/var/root", 9u) ||
		    rw_msbx_path_eq_or_under(path, "/var/hakios", 11u) ||
		    rw_msbx_path_eq_or_under(path, "/var/hakios_sapd", 16u) ||
		    rw_msbx_path_eq_or_under(path, "/var/hakios_clash", 17u) ||
		    rw_msbx_path_eq_or_under(path, "/var/hakios-effaceable", 22u) ||
		    rw_msbx_path_eq_or_under(path, "/var/hakios-keybag", 18u) ||
		    rw_msbx_path_eq_or_under(path, "/var/annibale", 13u) ||
		    rw_msbx_path_eq_or_under(path, "/var/anisetted.log", 18u) ||
		    rw_msbx_path_eq_or_under(path, "/var/sapd.log", 13u) ||
		    rw_msbx_path_eq_or_under(path, "/var/log/annibale_fpdec.log", 27u) ||
		    rw_msbx_path_eq_or_under(path, "/var/log/redwood_fpdec.log", 26u);
	case 'p':
		return rw_msbx_is_jb_mobile_library_path(path) ||
		    rw_msbx_path_eq_or_under(path, "/private/var/jb", 15u) ||
		    rw_msbx_path_eq_or_under(path, "/private/var/root", 17u) ||
		    rw_msbx_path_eq_or_under(path, "/private/etc/inject.conf", 24u) ||
		    rw_msbx_path_eq_or_under(path, "/private/etc/master.passwd", 26u) ||
		    rw_msbx_path_eq_or_under(path, "/private/var/hakios", 19u) ||
		    rw_msbx_path_eq_or_under(path, "/private/var/hakios_sapd", 24u) ||
		    rw_msbx_path_eq_or_under(path, "/private/var/hakios_clash", 25u) ||
		    rw_msbx_path_eq_or_under(path, "/private/var/hakios-effaceable", 30u) ||
		    rw_msbx_path_eq_or_under(path, "/private/var/hakios-keybag", 26u) ||
		    rw_msbx_path_eq_or_under(path, "/private/var/annibale", 21u) ||
		    rw_msbx_path_eq_or_under(path, "/private/var/anisetted.log", 26u) ||
		    rw_msbx_path_eq_or_under(path, "/private/var/sapd.log", 21u) ||
		    rw_msbx_path_eq_or_under(path, "/private/var/log/annibale_fpdec.log", 35u) ||
		    rw_msbx_path_eq_or_under(path, "/private/var/log/redwood_fpdec.log", 34u);
	case 'j':
		return rw_msbx_path_eq_or_under(path, "/jb", 3u);
	case 'a':
		return strcmp(path, "/annibale") == 0 ||
		    strcmp(path, "/annibale/") == 0 ||
		    rw_msbx_path_eq_or_under(path, "/annibale/etc", 13u) ||
		    rw_msbx_path_eq_or_under(path, "/annibale/bin", 13u) ||
		    rw_msbx_path_eq_or_under(path, "/annibale/sbin", 14u) ||
		    rw_msbx_path_eq_or_under(path, "/annibale/flash", 15u) ||
		    rw_msbx_path_eq_or_under(path, "/annibale/LaunchDaemons", 23u) ||
		    rw_msbx_path_eq_or_under(path, "/annibale/LaunchAngels", 22u);
	case 'A':
		return rw_msbx_path_eq_or_under(path, "/Applications/Sileo.app", 23u) ||
		    rw_msbx_path_eq_or_under(path, "/Applications/Cydia.app", 23u) ||
		    rw_msbx_path_eq_or_under(path, "/Applications/Zebra.app", 23u) ||
		    rw_msbx_path_eq_or_under(path, "/Applications/Filza.app", 23u) ||
		    rw_msbx_path_eq_or_under(path, "/Applications/NewTerm.app", 25u) ||
		    rw_msbx_path_eq_or_under(path, "/Applications/TrollStore.app", 28u) ||
		    rw_msbx_path_eq_or_under(path, "/Applications/AnnibaleControl.app", 33u);
	case 'L':
		return rw_msbx_path_eq_or_under(path, "/Library/LaunchDaemons", 22u);
	case 'S':
		return strncmp(path, "/System/Library/LaunchDaemons/com.annibale.", 43u) == 0 ||
		    strncmp(path, "/System/Library/LaunchDaemons/com.redwood.", 42u) == 0;
	case 'b':
		return rw_msbx_path_eq_or_under(path, "/bin/chmod", 10u) ||
		    rw_msbx_path_eq_or_under(path, "/bin/cp", 7u) ||
		    rw_msbx_path_eq_or_under(path, "/bin/mv", 7u) ||
		    rw_msbx_path_eq_or_under(path, "/bin/rm", 7u) ||
		    rw_msbx_path_eq_or_under(path, "/bin/mkdir", 10u) ||
		    rw_msbx_path_eq_or_under(path, "/bin/ps", 7u) ||
		    rw_msbx_path_eq_or_under(path, "/bin/df", 7u) ||
		    rw_msbx_path_eq_or_under(path, "/bin/bash", 9u) ||
		    rw_msbx_path_eq_or_under(path, "/bin/sh", 7u);
	case 's':
		return rw_msbx_path_eq_or_under(path, "/sbin/launchd.ios", 17u) ||
		    rw_msbx_path_eq_or_under(path, "/sbin/mount", 11u) ||
		    rw_msbx_path_eq_or_under(path, "/sbin/ifconfig", 14u) ||
		    rw_msbx_path_eq_or_under(path, "/sbin/route", 11u) ||
		    rw_msbx_path_eq_or_under(path, "/sbin/umount", 12u) ||
		    rw_msbx_path_eq_or_under(path, "/sbin/fsck", 10u);
	case 'e':
		return rw_msbx_path_eq_or_under(path, "/etc/inject.conf", 16u) ||
		    rw_msbx_path_eq_or_under(path, "/etc/master.passwd", 18u);
	case 'r':
		return strcmp(path, "/redwood") == 0 ||
		    strcmp(path, "/redwood/") == 0 ||
		    rw_msbx_path_eq_or_under(path, "/redwood/etc", 12u) ||
		    rw_msbx_path_eq_or_under(path, "/redwood/bin", 12u) ||
		    rw_msbx_path_eq_or_under(path, "/redwood/sbin", 13u) ||
		    rw_msbx_path_eq_or_under(path, "/redwood/flash", 14u) ||
		    rw_msbx_path_eq_or_under(path, "/redwood/LaunchDaemons", 22u) ||
		    rw_msbx_path_eq_or_under(path, "/redwood/LaunchAngels", 21u);
	case '.':
		return rw_msbx_path_eq_or_under(path, "/.b", 3u) ||
		    rw_msbx_path_eq_or_under(path, "/.procursus_strapped", 20u) ||
		    rw_msbx_path_eq_or_under(path, "/.bootstrapped_electra", 22u) ||
		    rw_msbx_path_eq_or_under(path, "/.installed_unc0ver", 19u) ||
		    rw_msbx_path_eq_or_under(path, "/.cydia_no_stash", 16u);
	default:
		return false;
	}
}

RW_MSBX_INLINE bool
rw_msbx_should_hide_jb_path(struct RwMiniSandboxState *st,
    uint32_t valcat, const char *path, uint32_t hideEnabled)
{
	if (hideEnabled == 0u || valcat != RW_MSBX_VALCAT_APP_STORE) {
		return false;
	}
	if (!rw_msbx_is_jb_hidden_path(path)) {
		return false;
	}
	if (st != NULL) {
		(void)__atomic_add_fetch(&st->jbHideCount, 1ULL, __ATOMIC_RELAXED);
	}
	return true;
}

RW_MSBX_INLINE bool
rw_msbx_should_deny_app_fork(struct RwMiniSandboxState *st,
    uint32_t valcat, uint32_t hideEnabled)
{
	if (hideEnabled == 0u || valcat != RW_MSBX_VALCAT_APP_STORE) {
		return false;
	}
	if (st != NULL) {
		(void)__atomic_add_fetch(&st->jbForkDenyCount, 1ULL, __ATOMIC_RELAXED);
	}
	return true;
}

RW_MSBX_INLINE bool
rw_msbx_is_app_write_denied_dir(const char *path)
{
	if (path == NULL || path[0] != '/') {
		return false;
	}
	path = rw_msbx_skip_extra_slashes(path);
	if (strcmp(path, "/") == 0 ||
	    strcmp(path, "/private") == 0 ||
	    strcmp(path, "/private/var") == 0 ||
	    strcmp(path, "/var") == 0 ||
	    strcmp(path, "/private/var/mobile") == 0 ||
	    strcmp(path, "/var/mobile") == 0 ||
	    strcmp(path, "/private/var/mobile/Library") == 0 ||
	    strcmp(path, "/var/mobile/Library") == 0 ||
	    strcmp(path, "/private/etc") == 0 ||
	    strcmp(path, "/etc") == 0 ||
	    strcmp(path, "/Applications") == 0 ||
	    strcmp(path, "/Library") == 0 ||
	    strcmp(path, "/System") == 0 ||
	    strcmp(path, "/usr") == 0 ||
	    strcmp(path, "/bin") == 0 ||
	    strcmp(path, "/sbin") == 0) {
		return true;
	}
	return rw_msbx_path_eq_or_under(path, "/private/var/tmp", 16u) ||
	    rw_msbx_path_eq_or_under(path, "/var/tmp", 8u) ||
	    rw_msbx_path_eq_or_under(path, "/tmp", 4u) ||
	    rw_msbx_path_eq_or_under(path, "/jb", 3u) ||
	    rw_msbx_path_eq_or_under(path, "/var/jb", 7u) ||
	    rw_msbx_path_eq_or_under(path, "/private/var/jb", 15u) ||
	    rw_msbx_path_eq_or_under(path, "/annibale", 9u) ||
	    rw_msbx_path_eq_or_under(path, "/redwood", 8u) ||
	    rw_msbx_path_eq_or_under(path, "/private/var/hakios", 19u) ||
	    rw_msbx_path_eq_or_under(path, "/private/var/hakios_sapd", 24u) ||
	    rw_msbx_path_eq_or_under(path, "/private/var/hakios_clash", 25u);
}

RW_MSBX_INLINE bool
rw_msbx_is_app_write_denied_path(const char *path)
{
	if (path == NULL || path[0] != '/') {
		return false;
	}
	path = rw_msbx_skip_extra_slashes(path);
	if (rw_msbx_is_app_write_denied_dir(path)) {
		return true;
	}
	return rw_msbx_path_is_direct_child(path, "/private", 8u) ||
	    rw_msbx_path_is_direct_child(path, "/private/var", 12u) ||
	    rw_msbx_path_is_direct_child(path, "/var", 4u) ||
	    rw_msbx_path_is_direct_child(path, "/private/var/mobile", 19u) ||
	    rw_msbx_path_is_direct_child(path, "/var/mobile", 11u) ||
	    rw_msbx_path_is_direct_child(path, "/private/var/mobile/Library", 27u) ||
	    rw_msbx_path_is_direct_child(path, "/var/mobile/Library", 19u) ||
	    rw_msbx_path_eq_or_under(path, "/private/etc", 12u) ||
	    rw_msbx_path_eq_or_under(path, "/Applications", 13u) ||
	    rw_msbx_path_eq_or_under(path, "/System", 7u);
}

RW_MSBX_INLINE bool
rw_msbx_should_deny_app_write(struct RwMiniSandboxState *st, uint32_t valcat,
    const char *path, bool isParentDir, uint32_t hideEnabled)
{
	if (hideEnabled == 0u || valcat != RW_MSBX_VALCAT_APP_STORE) {
		return false;
	}
	bool match = isParentDir ? rw_msbx_is_app_write_denied_dir(path)
	                         : rw_msbx_is_app_write_denied_path(path);
	if (!match) {
		return false;
	}
	if (st != NULL) {
		(void)__atomic_add_fetch(&st->jbWriteDenyCount, 1ULL, __ATOMIC_RELAXED);
	}
	return true;
}

RW_MSBX_INLINE bool
rw_msbx_is_app_readdir_denied_dir(const char *path)
{
	if (path == NULL || path[0] != '/') {
		return false;
	}
	path = rw_msbx_skip_extra_slashes(path);
	if (strcmp(path, "/") == 0 ||
	    strcmp(path, "/Applications") == 0 ||
	    strcmp(path, "/bin") == 0 ||
	    strcmp(path, "/sbin") == 0 ||
	    strcmp(path, "/private/var") == 0 ||
	    strcmp(path, "/var") == 0 ||
	    strcmp(path, "/private/var/tmp") == 0 ||
	    strcmp(path, "/var/tmp") == 0 ||
	    strcmp(path, "/private/var/mobile") == 0 ||
	    strcmp(path, "/var/mobile") == 0 ||
	    strcmp(path, "/private/var/mobile/Library/HTTPStorages") == 0 ||
	    strcmp(path, "/var/mobile/Library/HTTPStorages") == 0 ||
	    strcmp(path, "/private/var/mobile/Library/Saved Application State") == 0 ||
	    strcmp(path, "/var/mobile/Library/Saved Application State") == 0 ||
	    strcmp(path, "/private/var/mobile/Library/SplashBoard") == 0 ||
	    strcmp(path, "/var/mobile/Library/SplashBoard") == 0 ||
	    strcmp(path, "/private/var/mobile/Library/Preferences") == 0 ||
	    strcmp(path, "/var/mobile/Library/Preferences") == 0 ||
	    strcmp(path, "/private/var/mobile/Library/Caches") == 0 ||
	    strcmp(path, "/var/mobile/Library/Caches") == 0 ||
	    strcmp(path, "/annibale") == 0 ||
	    strcmp(path, "/redwood") == 0) {
		return true;
	}
	return rw_msbx_path_eq_or_under(path, "/jb", 3u) ||
	    rw_msbx_path_eq_or_under(path, "/var/jb", 7u) ||
	    rw_msbx_path_eq_or_under(path, "/private/var/jb", 15u) ||
	    rw_msbx_path_eq_or_under(path, "/private/var/hakios", 19u) ||
	    rw_msbx_path_eq_or_under(path, "/private/var/hakios_sapd", 24u) ||
	    rw_msbx_path_eq_or_under(path, "/private/var/hakios_clash", 25u);
}

RW_MSBX_INLINE bool
rw_msbx_should_deny_app_readdir(struct RwMiniSandboxState *st, uint32_t valcat,
    const char *path, uint32_t hideEnabled)
{
	if (hideEnabled == 0u || valcat != RW_MSBX_VALCAT_APP_STORE) {
		return false;
	}
	if (!rw_msbx_is_app_readdir_denied_dir(path)) {
		return false;
	}
	if (st != NULL) {
		(void)__atomic_add_fetch(&st->jbReaddirDenyCount, 1ULL, __ATOMIC_RELAXED);
	}
	return true;
}

RW_MSBX_INLINE bool
rw_msbx_is_jb_probe_port(uint16_t portHostOrder)
{
	return portHostOrder == 22u ||
	    portHostOrder == 44u ||
	    portHostOrder == 2222u ||
	    portHostOrder == 6969u ||
	    portHostOrder == 8099u ||
	    portHostOrder == 27042u;
}

RW_MSBX_INLINE bool
rw_msbx_is_loopback_ipv4(uint32_t addrHostOrder)
{
	return ((addrHostOrder >> 24) == 127u) || (addrHostOrder == 0u);
}

RW_MSBX_INLINE bool
rw_msbx_is_loopback_ipv6(const uint8_t addr16[16])
{
	if (addr16 == NULL) {
		return false;
	}
	for (size_t i = 0u; i < 10u; i++) {
		if (addr16[i] != 0u) {
			return false;
		}
	}
	if (addr16[10] == 0u && addr16[11] == 0u &&
	    addr16[12] == 0u && addr16[13] == 0u && addr16[14] == 0u &&
	    (addr16[15] == 1u || addr16[15] == 0u)) {
		return true;
	}
	if (addr16[10] == 0xffu && addr16[11] == 0xffu) {
		if (addr16[12] == 127u) {
			return true;
		}
		if (addr16[12] == 0u && addr16[13] == 0u &&
		    addr16[14] == 0u && addr16[15] == 0u) {
			return true;
		}
	}
	return false;
}

RW_MSBX_INLINE bool
rw_msbx_should_deny_app_connect(struct RwMiniSandboxState *st, uint32_t valcat,
    uint32_t saFamily, uint16_t portHostOrder, uint32_t ipv4HostOrder,
    const uint8_t *ipv6Bytes16, uint32_t hideEnabled)
{
	if (hideEnabled == 0u || !rw_msbx_is_jb_probe_port(portHostOrder)) {
		return false;
	}
	bool isLoopback = false;
	if (saFamily == RW_MSBX_AF_INET) {
		isLoopback = rw_msbx_is_loopback_ipv4(ipv4HostOrder);
	} else if (saFamily == RW_MSBX_AF_INET6) {
		isLoopback = rw_msbx_is_loopback_ipv6(ipv6Bytes16);
	}
	if (!isLoopback || valcat != RW_MSBX_VALCAT_APP_STORE) {
		return false;
	}
	if (st != NULL) {
		(void)__atomic_add_fetch(&st->jbPortDenyCount, 1ULL, __ATOMIC_RELAXED);
	}
	return true;
}

RW_MSBX_INLINE bool
rw_msbx_should_deny_app_sysctl(struct RwMiniSandboxState *st, uint32_t valcat,
    const char *namestring, bool isWrite, uint32_t hideEnabled)
{
	if (hideEnabled == 0u || isWrite || namestring == NULL || namestring[0] != 'k') {
		return false;
	}
	bool match = (strcmp(namestring, RW_MSBX_BOOTARGS_SYSCTL) == 0 ||
	    strcmp(namestring, RW_MSBX_EXEC_INJECT_SYSCTL) == 0 ||
	    strncmp(namestring, "kern.annibale.", 14u) == 0 ||
	    strncmp(namestring, "kern.proc.all", 13u) == 0 ||
	    strncmp(namestring, "kern.proc.pgrp", 14u) == 0 ||
	    strncmp(namestring, "kern.proc.tty", 13u) == 0 ||
	    strncmp(namestring, "kern.proc.uid", 13u) == 0 ||
	    strncmp(namestring, "kern.proc.ruid", 14u) == 0);
	if (!match || valcat != RW_MSBX_VALCAT_APP_STORE) {
		return false;
	}
	if (st != NULL) {
		(void)__atomic_add_fetch(&st->jbSysctlDenyCount, 1ULL, __ATOMIC_RELAXED);
	}
	return true;
}

RW_MSBX_INLINE bool
rw_msbx_should_deny_app_global_proc_info(struct RwMiniSandboxState *st,
    uint32_t valcat, uint32_t hideEnabled)
{
	if (hideEnabled == 0u || valcat != RW_MSBX_VALCAT_APP_STORE) {
		return false;
	}
	if (st != NULL) {
		(void)__atomic_add_fetch(&st->jbProcInfoDenyCount, 1ULL, __ATOMIC_RELAXED);
	}
	return true;
}

RW_MSBX_INLINE uint64_t
rw_msbx_amfi_dyld_policy_flags(struct RwMiniSandboxState *st, uint32_t valcat,
    uint32_t hideEnabled)
{
	if (hideEnabled != 0u && valcat == RW_MSBX_VALCAT_APP_STORE) {
		if (st != NULL) {
			(void)__atomic_add_fetch(&st->jbAmfiParityCount, 1ULL, __ATOMIC_RELAXED);
		}
		return 0x001ULL;
	}
	return 0x1ffULL;
}

RW_MSBX_INLINE uint64_t
rw_msbx_amfi_bootarg_state(struct RwMiniSandboxState *st, uint32_t valcat,
    uint32_t hideEnabled)
{
	if (hideEnabled != 0u && valcat == RW_MSBX_VALCAT_APP_STORE) {
		if (st != NULL) {
			(void)__atomic_add_fetch(&st->jbAmfiParityCount, 1ULL, __ATOMIC_RELAXED);
		}
		return 0ULL;
	}
	return 0x86ULL;
}

RW_MSBX_INLINE bool
rw_msbx_is_hidden_mount_entry(const char *mnton, const char *mntfrom, const char *fstype)
{
	if (mnton != NULL &&
	    (rw_msbx_path_eq_or_under(mnton, "/annibale", 9u) ||
	     rw_msbx_path_eq_or_under(mnton, "/redwood", 8u))) {
		return true;
	}
	if (mntfrom != NULL &&
	    (rw_msbx_path_eq_or_under(mntfrom, "/annibale", 9u) ||
	     rw_msbx_path_eq_or_under(mntfrom, "/redwood", 8u))) {
		return true;
	}
	if (fstype != NULL && strcmp(fstype, "bindfs") == 0) {
		return true;
	}
	return false;
}

RW_MSBX_INLINE bool
rw_msbx_should_hide_mount(struct RwMiniSandboxState *st, uint32_t valcat,
    const char *mnton, const char *mntfrom, const char *fstype, uint32_t hideEnabled)
{
	if (hideEnabled == 0u || valcat != RW_MSBX_VALCAT_APP_STORE) {
		return false;
	}
	if (!rw_msbx_is_hidden_mount_entry(mnton, mntfrom, fstype)) {
		return false;
	}
	if (st != NULL) {
		(void)__atomic_add_fetch(&st->jbMountHideCount, 1ULL, __ATOMIC_RELAXED);
	}
	return true;
}

RW_MSBX_INLINE bool
rw_msbx_sandbox_check_should_deny(uint32_t valcat, const char *opName,
    bool isSelf, uint32_t hideEnabled)
{
	if (hideEnabled == 0u || valcat != RW_MSBX_VALCAT_APP_STORE) {
		return false;
	}
	if (opName == NULL || opName[0] == '\0') {
		return true;
	}
	if (strcmp(opName, "process-fork") == 0 ||
	    strncmp(opName, "process-exec", 12u) == 0 ||
	    strcmp(opName, "mach-task-name") == 0) {
		return true;
	}
	if (!isSelf && strcmp(opName, "process-info-pidinfo") == 0) {
		return true;
	}
	return false;
}

RW_MSBX_INLINE bool
rw_msbx_should_deny_app_dir_read(struct RwMiniSandboxState *st, uint32_t valcat,
    const char *path, uint32_t hideEnabled)
{
	if (hideEnabled == 0u || valcat != RW_MSBX_VALCAT_APP_STORE || path == NULL) {
		return false;
	}
	path = rw_msbx_skip_extra_slashes(path);
	bool match = (strcmp(path, "/Applications") == 0 ||
	    strcmp(path, "/Library/Ringtones") == 0 ||
	    strcmp(path, "/usr/libexec") == 0 ||
	    strcmp(path, "/bin") == 0 ||
	    strcmp(path, "/sbin") == 0);
	if (!match) {
		return false;
	}
	if (st != NULL) {
		(void)__atomic_add_fetch(&st->jbReaddirDenyCount, 1ULL, __ATOMIC_RELAXED);
	}
	return true;
}

RW_MSBX_INLINE bool
rw_msbx_is_hidden_iokit_prop(const char *name)
{
	if (name == NULL || name[0] == '\0') {
		return false;
	}
	return strcmp(name, "debug-enabled") == 0 ||
	    strcmp(name, "boot-manifest-hash") == 0 ||
	    strcmp(name, "IOKitBuildVersion") == 0 ||
	    strcmp(name, "IOKitDiagnostics") == 0 ||
	    strncmp(name, "hakios,", 7u) == 0 ||
	    strncmp(name, "annibale,", 9u) == 0;
}

RW_MSBX_INLINE bool
rw_msbx_should_deny_iokit_prop(struct RwMiniSandboxState *st, uint32_t valcat,
    const char *name, uint32_t hideEnabled)
{
	if (hideEnabled == 0u || valcat != RW_MSBX_VALCAT_APP_STORE) {
		return false;
	}
	if (!rw_msbx_is_hidden_iokit_prop(name)) {
		return false;
	}
	if (st != NULL) {
		(void)__atomic_add_fetch(&st->jbIokitDenyCount, 1ULL, __ATOMIC_RELAXED);
	}
	return true;
}

RW_MSBX_INLINE bool
rw_msbx_jb_diag_path_is_noise(const char *path)
{
	if (path == NULL || path[0] != '/') {
		return true;
	}
	return strcmp(path, "/") == 0 ||
	    strncmp(path, "/System/Library/", 16u) == 0 ||
	    strncmp(path, "/usr/lib/", 9u) == 0 ||
	    strncmp(path, "/usr/share/", 11u) == 0 ||
	    strncmp(path, "/private/var/containers/Bundle/", 31u) == 0 ||
	    strncmp(path, "/private/var/mobile/Containers/", 31u) == 0 ||
	    strncmp(path, "/private/var/folders/", 21u) == 0 ||
	    strncmp(path, "/private/preboot/Cryptexes/", 27u) == 0 ||
	    strncmp(path, "/dev/", 5u) == 0;
}

RW_MSBX_INLINE bool
rw_msbx_jb_diag_sysctl_is_noise(const char *name)
{
	if (name == NULL || name[0] == '\0') {
		return true;
	}
	return strncmp(name, "hw.optional.", 12u) == 0 ||
	    strncmp(name, "hw.perflevel", 12u) == 0 ||
	    strncmp(name, "hw.cache", 8u) == 0 ||
	    strncmp(name, "vm.", 3u) == 0 ||
	    strncmp(name, "net.", 4u) == 0;
}

#ifdef __cplusplus
}
#endif

#endif /* _SECURITY_KERN_MINIMAC_POLICY_H_ */
