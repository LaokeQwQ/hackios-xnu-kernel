/* SPDX-License-Identifier: MIT */
/*
 * kern_minimac_parity.inc -- App Store third-party stock iOS runtime parity
 * MAC policy hooks, dual-ring probe audit, and telemetry sysctls.
 *
 * Included by kern_minimac.c. Adapted from GIT-LINCC/nx789j-hakios-ios26.
 */

_Static_assert(FWRITE == RW_MSBX_FWRITE, "RW_MSBX_FWRITE must match BSD FWRITE");
_Static_assert(VWRITE == RW_MSBX_VWRITE, "RW_MSBX_VWRITE must match BSD VWRITE");
_Static_assert(AF_INET == RW_MSBX_AF_INET, "RW_MSBX_AF_INET must match BSD AF_INET");
_Static_assert(AF_INET6 == RW_MSBX_AF_INET6, "RW_MSBX_AF_INET6 must match BSD AF_INET6");
_Static_assert(makedev(0, 0) == RW_MSBX_CONSOLE_RDEV, "RW_MSBX_CONSOLE_RDEV must match /dev/console");
_Static_assert(CS_ADHOC == RW_MSBX_CS_ADHOC, "RW_MSBX_CS_ADHOC must match XNU CS_ADHOC");
_Static_assert(CS_VALIDATION_CATEGORY_PLATFORM == RW_MSBX_VALCAT_PLATFORM, "VALCAT_PLATFORM mismatch");
_Static_assert(CS_VALIDATION_CATEGORY_APP_STORE == RW_MSBX_VALCAT_APP_STORE, "VALCAT_APP_STORE mismatch");
_Static_assert(CS_MAX_TEAMID_LEN == RW_MSBX_MAX_TEAMID_LEN, "MAX_TEAMID_LEN mismatch");

SYSCTL_DECL(_kern_annibale);

static struct RwMiniSandboxState minisandbox_state;
static TUNABLE(uint32_t, miniamfi_app_no_platform, "miniamfi_app_no_platform", 1);
static TUNABLE(uint32_t, hakios_hide_jb_apps, "hakios_hide_jb_apps", 1);
static TUNABLE(uint32_t, minisandbox_log_verbose, "minisandbox_log", 0);

extern int csproc_get_validation_category(struct proc *, unsigned int *);

bool rw_minimac_extract_teamid(const char *team_ent, const char *app_id_ent,
    char *out_buf, size_t out_size);
bool rw_minimac_should_hide_jb_path(proc_t p, const char *path);
bool rw_minimac_should_hide_mount(proc_t p, const char *mnton, const char *mntfrom,
    const char *fstype);
bool rw_minimac_is_app_store_hidden(proc_t p);
bool rw_minimac_jb_diag_active(void);
void rw_minimac_jb_diag_namei(proc_t p, const char *path, int kind);
void rw_minimac_jb_diag_csops(proc_t p, uint32_t ops, uint32_t flags);

#define RW_JB_DIAG_SLOTS 64u
#define RW_JB_DIAG_ENTRY_LEN 64u

static char rw_jb_diag_comm[32];
static uint32_t rw_jb_diag_enabled;
static uint32_t rw_jb_diag_count;
static uint32_t rw_jb_diag_total;
static char rw_jb_diag_ring[RW_JB_DIAG_SLOTS][RW_JB_DIAG_ENTRY_LEN];
static uint32_t rw_jb_diag2_count;
static uint32_t rw_jb_diag2_total;
static char rw_jb_diag2_ring[RW_JB_DIAG_SLOTS][RW_JB_DIAG_ENTRY_LEN];

bool
rw_minimac_is_app_store_hidden(proc_t p)
{
	if (hakios_hide_jb_apps == 0u || p == PROC_NULL) {
		return false;
	}
	unsigned int valcat = CS_VALIDATION_CATEGORY_INVALID;
	if (csproc_get_validation_category(p, &valcat) != 0) {
		return false;
	}
	return valcat == CS_VALIDATION_CATEGORY_APP_STORE;
}

bool
rw_minimac_jb_diag_active(void)
{
	return __atomic_load_n(&rw_jb_diag_enabled, __ATOMIC_RELAXED) != 0u;
}

static bool
rw_jb_diag_proc_matches(proc_t p)
{
	if (p == PROC_NULL || __atomic_load_n(&rw_jb_diag_enabled, __ATOMIC_RELAXED) == 0u) {
		return false;
	}
	if (rw_jb_diag_comm[0] == '\0') {
		return false;
	}
	return strcmp(p->p_comm, rw_jb_diag_comm) == 0 ||
	    strcmp(p->p_name, rw_jb_diag_comm) == 0;
}

static uint32_t rw_jb_diag_spin;

static inline void
rw_jb_diag_lock(void)
{
	while (__atomic_exchange_n(&rw_jb_diag_spin, 1u, __ATOMIC_ACQUIRE) != 0u) {
		__asm__ volatile ("yield" ::: "memory");
	}
}

static inline void
rw_jb_diag_unlock(void)
{
	__atomic_store_n(&rw_jb_diag_spin, 0u, __ATOMIC_RELEASE);
}

static void
rw_jb_diag_push_ring(char ring[RW_JB_DIAG_SLOTS][RW_JB_DIAG_ENTRY_LEN],
    uint32_t *cntp, uint32_t *totp, char tag, char verdict, const char *detail)
{
	if (detail == NULL || detail[0] == '\0') {
		detail = "-";
	}
	char line[RW_JB_DIAG_ENTRY_LEN];
	line[0] = tag;
	line[1] = verdict;
	line[2] = ':';
	size_t i = 3u;
	for (size_t j = 0u; detail[j] != '\0' && i + 1u < sizeof(line); j++) {
		unsigned char c = (unsigned char)detail[j];
		line[i++] = (c >= 0x20u && c < 0x7fu) ? (char)c : '?';
	}
	line[i] = '\0';

	rw_jb_diag_lock();
	(void)__atomic_add_fetch(totp, 1u, __ATOMIC_RELAXED);
	uint32_t cnt = __atomic_load_n(cntp, __ATOMIC_ACQUIRE);
	if (cnt > RW_JB_DIAG_SLOTS) {
		cnt = RW_JB_DIAG_SLOTS;
	}
	for (uint32_t s = 0u; s < cnt; s++) {
		if (strncmp(ring[s], line, RW_JB_DIAG_ENTRY_LEN) == 0) {
			rw_jb_diag_unlock();
			return;
		}
	}
	if (cnt < RW_JB_DIAG_SLOTS) {
		memcpy(ring[cnt], line, i + 1u);
		__atomic_store_n(cntp, cnt + 1u, __ATOMIC_RELEASE);
	}
	rw_jb_diag_unlock();
}

static void
rw_jb_diag_push(char tag, char verdict, const char *detail)
{
	rw_jb_diag_push_ring(rw_jb_diag_ring, &rw_jb_diag_count, &rw_jb_diag_total,
	    tag, verdict, detail);
}

static void
rw_jb_diag_push_miss(const char *detail)
{
	rw_jb_diag_push_ring(rw_jb_diag2_ring, &rw_jb_diag2_count, &rw_jb_diag2_total,
	    'N', 'X', detail);
}

static void
rw_jb_diag_push_port(char verdict, uint16_t port)
{
	char pbuf[12];
	char rev[6];
	size_t n = 0u;
	uint16_t v = port;
	do {
		rev[n++] = (char)('0' + (v % 10u));
		v = (uint16_t)(v / 10u);
	} while (v != 0u && n < sizeof(rev));
	pbuf[0] = 'l';
	pbuf[1] = 'o';
	pbuf[2] = ':';
	size_t o = 3u;
	while (n > 0u) {
		pbuf[o++] = rev[--n];
	}
	pbuf[o] = '\0';
	rw_jb_diag_push('C', verdict, pbuf);
}

void
rw_minimac_jb_diag_namei(proc_t p, const char *path, int kind)
{
	if (!rw_jb_diag_proc_matches(p) || path == NULL) {
		return;
	}
	if (kind == 1) {
		rw_jb_diag_push('N', 'H', path);
		return;
	}
	if (rw_msbx_jb_diag_path_is_noise(path)) {
		return;
	}
	if (kind == 2) {
		rw_jb_diag_push('N', 'E', path);
	} else if (!rw_msbx_is_jb_hidden_path(path)) {
		rw_jb_diag_push_miss(path);
	}
}

void
rw_minimac_jb_diag_csops(proc_t p, uint32_t ops, uint32_t flags)
{
	if (!rw_jb_diag_proc_matches(p)) {
		return;
	}
	static const char hex[] = "0123456789abcdef";
	char buf[24];
	size_t o = 0u;
	buf[o++] = 'o';
	buf[o++] = 'p';
	buf[o++] = hex[(ops >> 4) & 0xfu];
	buf[o++] = hex[ops & 0xfu];
	buf[o++] = ':';
	for (int sh = 28; sh >= 0; sh -= 4) {
		buf[o++] = hex[(flags >> (unsigned int)sh) & 0xfu];
	}
	buf[o] = '\0';
	rw_jb_diag_push('C', 'S', buf);
}

bool
rw_minimac_extract_teamid(const char *team_ent, const char *app_id_ent,
    char *out_buf, size_t out_size)
{
	return rw_msbx_extract_teamid_from_entitlements(&minisandbox_state,
	    team_ent, app_id_ent, out_buf, out_size);
}

bool
rw_minimac_should_hide_jb_path(proc_t p, const char *path)
{
	if (hakios_hide_jb_apps == 0u || p == PROC_NULL ||
	    !rw_msbx_is_jb_hidden_path(path)) {
		return false;
	}
	unsigned int valcat = CS_VALIDATION_CATEGORY_INVALID;
	if (csproc_get_validation_category(p, &valcat) != 0) {
		return false;
	}
	return rw_msbx_should_hide_jb_path(&minisandbox_state,
	    (uint32_t)valcat, path, hakios_hide_jb_apps);
}

bool
rw_minimac_should_hide_mount(proc_t p, const char *mnton, const char *mntfrom,
    const char *fstype)
{
	bool diag = (p != PROC_NULL && rw_jb_diag_proc_matches(p));
	if (hakios_hide_jb_apps == 0u || p == PROC_NULL ||
	    !rw_msbx_is_hidden_mount_entry(mnton, mntfrom, fstype)) {
		if (diag && mnton != NULL) {
			rw_jb_diag_push('M', 'P', mnton);
		}
		return false;
	}
	unsigned int valcat = CS_VALIDATION_CATEGORY_INVALID;
	if (csproc_get_validation_category(p, &valcat) != 0) {
		if (diag && mnton != NULL) {
			rw_jb_diag_push('M', 'P', mnton);
		}
		return false;
	}
	bool hide = rw_msbx_should_hide_mount(&minisandbox_state,
	    (uint32_t)valcat, mnton, mntfrom, fstype, hakios_hide_jb_apps);
	if (diag && mnton != NULL) {
		rw_jb_diag_push('M', hide ? 'H' : 'P', mnton);
	}
	return hide;
}

static int
minisandbox_system_check_sysctlbyname(__unused kauth_cred_t cred,
    const char *namestring, __unused int *name, __unused size_t namelen,
    __unused user_addr_t oldctl, __unused size_t oldlen,
    user_addr_t newctl, size_t newlen)
{
	if (namestring == NULL || newctl != 0 || newlen != 0) {
		return 0;
	}
	proc_t proc = current_proc();
	bool diag = (proc != PROC_NULL && rw_jb_diag_proc_matches(proc) &&
	    !rw_msbx_jb_diag_sysctl_is_noise(namestring));
	if (namestring[0] != 'k') {
		if (diag) {
			rw_jb_diag_push('S', 'P', namestring);
		}
		return 0;
	}
	bool is_bootargs = (strcmp(namestring, RW_MSBX_BOOTARGS_SYSCTL) == 0);
	bool is_cand = is_bootargs ||
	    strcmp(namestring, RW_MSBX_EXEC_INJECT_SYSCTL) == 0 ||
	    strncmp(namestring, "kern.annibale.", 14u) == 0 ||
	    strncmp(namestring, "kern.proc.", 10u) == 0;
	if (!is_cand) {
		if (diag) {
			rw_jb_diag_push('S', 'P', namestring);
		}
		return 0;
	}
	if (proc == PROC_NULL) {
		return 0;
	}
	if (is_bootargs && minisandbox_log_verbose == 0u &&
	    rw_msbx_should_deny_bootargs_sysctl(&minisandbox_state, namestring,
	    false, proc->p_comm, proc->p_name, minisandbox_log_verbose)) {
		return EPERM;
	}
	if (hakios_hide_jb_apps != 0u) {
		unsigned int valcat = CS_VALIDATION_CATEGORY_INVALID;
		if (csproc_get_validation_category(proc, &valcat) == 0 &&
		    rw_msbx_should_deny_app_sysctl(&minisandbox_state, (uint32_t)valcat,
		    namestring, false, hakios_hide_jb_apps)) {
			if (diag) {
				rw_jb_diag_push('S', 'D', namestring);
			}
			return EPERM;
		}
	}
	if (diag) {
		rw_jb_diag_push('S', 'P', namestring);
	}
	return 0;
}

static int
minisandbox_vnode_check_open(__unused kauth_cred_t cred, struct vnode *vp,
    __unused struct label *label, int acc_mode)
{
	if (vp == NULL) {
		return 0;
	}
	if ((acc_mode & FWRITE) == 0) {
		if (vp->v_type == VDIR && hakios_hide_jb_apps != 0u) {
			proc_t proc = current_proc();
			unsigned int valcat = CS_VALIDATION_CATEGORY_INVALID;
			if (proc != PROC_NULL &&
			    csproc_get_validation_category(proc, &valcat) == 0 &&
			    valcat == CS_VALIDATION_CATEGORY_APP_STORE) {
				char pathbuf[256];
				int pathlen = (int)sizeof(pathbuf);
				if (vn_getpath(vp, pathbuf, &pathlen) == 0) {
					bool deny = rw_msbx_should_deny_app_dir_read(&minisandbox_state,
					    (uint32_t)valcat, pathbuf, hakios_hide_jb_apps);
					if (deny) {
						return EPERM;
					}
				}
			}
		}
		return 0;
	}
	if (vp->v_type == VCHR) {
		uint32_t rdev = (uint32_t)vnode_specrdev(vp);
		if (rdev != RW_MSBX_CONSOLE_RDEV) {
			return 0;
		}
		proc_t proc = current_proc();
		if (proc != PROC_NULL &&
		    rw_msbx_should_deny_console_open(&minisandbox_state, true, rdev, acc_mode,
		    proc->p_comm, proc->p_name, minisandbox_log_verbose)) {
			return EPERM;
		}
		return 0;
	}
	if (vp->v_type == VREG && hakios_hide_jb_apps != 0u) {
		proc_t proc = current_proc();
		unsigned int valcat = CS_VALIDATION_CATEGORY_INVALID;
		if (proc == PROC_NULL ||
		    csproc_get_validation_category(proc, &valcat) != 0 ||
		    valcat != CS_VALIDATION_CATEGORY_APP_STORE) {
			return 0;
		}
		char pathbuf[384];
		int pathlen = (int)sizeof(pathbuf);
		if (vn_getpath(vp, pathbuf, &pathlen) == 0 &&
		    rw_msbx_should_deny_app_write(&minisandbox_state, (uint32_t)valcat,
		    pathbuf, false, hakios_hide_jb_apps)) {
			return EPERM;
		}
	}
	return 0;
}

static int
minisandbox_vnode_check_create(__unused kauth_cred_t cred, struct vnode *dvp,
    __unused struct label *dlabel, __unused struct componentname *cnp,
    __unused struct vnode_attr *vap)
{
	if (hakios_hide_jb_apps == 0u || dvp == NULL) {
		return 0;
	}
	proc_t proc = current_proc();
	unsigned int valcat = CS_VALIDATION_CATEGORY_INVALID;
	if (proc == PROC_NULL ||
	    csproc_get_validation_category(proc, &valcat) != 0 ||
	    valcat != CS_VALIDATION_CATEGORY_APP_STORE) {
		return 0;
	}
	char pathbuf[384];
	int pathlen = (int)sizeof(pathbuf);
	if (vn_getpath(dvp, pathbuf, &pathlen) == 0 &&
	    rw_msbx_should_deny_app_write(&minisandbox_state, (uint32_t)valcat,
	    pathbuf, true, hakios_hide_jb_apps)) {
		return EPERM;
	}
	return 0;
}

static int
minisandbox_vnode_check_access(__unused kauth_cred_t cred, struct vnode *vp,
    __unused struct label *label, int acc_mode)
{
	if (hakios_hide_jb_apps == 0u || vp == NULL || (acc_mode & VWRITE) == 0) {
		return 0;
	}
	proc_t proc = current_proc();
	unsigned int valcat = CS_VALIDATION_CATEGORY_INVALID;
	if (proc == PROC_NULL ||
	    csproc_get_validation_category(proc, &valcat) != 0 ||
	    valcat != CS_VALIDATION_CATEGORY_APP_STORE) {
		return 0;
	}
	char pathbuf[384];
	int pathlen = (int)sizeof(pathbuf);
	if (vn_getpath(vp, pathbuf, &pathlen) == 0 &&
	    rw_msbx_should_deny_app_write(&minisandbox_state, (uint32_t)valcat,
	    pathbuf, false, hakios_hide_jb_apps)) {
		return EACCES;
	}
	return 0;
}

static int
minisandbox_vnode_check_readdir(__unused kauth_cred_t cred, struct vnode *dvp,
    __unused struct label *dlabel)
{
	if (hakios_hide_jb_apps == 0u || dvp == NULL) {
		return 0;
	}
	proc_t proc = current_proc();
	unsigned int valcat = CS_VALIDATION_CATEGORY_INVALID;
	if (proc == PROC_NULL ||
	    csproc_get_validation_category(proc, &valcat) != 0 ||
	    valcat != CS_VALIDATION_CATEGORY_APP_STORE) {
		return 0;
	}
	char pathbuf[384];
	int pathlen = (int)sizeof(pathbuf);
	if (vn_getpath(dvp, pathbuf, &pathlen) == 0 &&
	    rw_msbx_should_deny_app_readdir(&minisandbox_state, (uint32_t)valcat,
	    pathbuf, hakios_hide_jb_apps)) {
		return EPERM;
	}
	return 0;
}

static int
minisandbox_proc_check_fork(__unused kauth_cred_t cred, struct proc *proc)
{
	if (hakios_hide_jb_apps == 0u || proc == PROC_NULL) {
		return 0;
	}
	unsigned int valcat = CS_VALIDATION_CATEGORY_INVALID;
	if (csproc_get_validation_category(proc, &valcat) != 0) {
		return 0;
	}
	if (rw_msbx_should_deny_app_fork(&minisandbox_state, (uint32_t)valcat,
	    hakios_hide_jb_apps)) {
		if (rw_jb_diag_proc_matches(proc)) {
			rw_jb_diag_push('F', 'D', "fork");
		}
		return EPERM;
	}
	return 0;
}

static int
minisandbox_socket_check_connect(__unused kauth_cred_t cred, __unused socket_t so,
    __unused struct label *socklabel, struct sockaddr *addr)
{
	if (hakios_hide_jb_apps == 0u || addr == NULL) {
		return 0;
	}
	uint32_t fam = (uint32_t)addr->sa_family;
	uint16_t port = 0u;
	uint32_t ipv4 = 0u;
	uint8_t ipv6_buf[16];
	const uint8_t *ipv6 = NULL;
	bool is_lo = false;
	if (fam == AF_INET) {
		if (addr->sa_len < sizeof(struct sockaddr_in)) {
			return 0;
		}
		struct sockaddr_in sin;
		memcpy(&sin, addr, sizeof(sin));
		port = ntohs(sin.sin_port);
		ipv4 = ntohl(sin.sin_addr.s_addr);
		is_lo = rw_msbx_is_loopback_ipv4(ipv4);
	} else if (fam == AF_INET6) {
		if (addr->sa_len < sizeof(struct sockaddr_in6)) {
			return 0;
		}
		struct sockaddr_in6 sin6;
		memcpy(&sin6, addr, sizeof(sin6));
		port = ntohs(sin6.sin6_port);
		memcpy(ipv6_buf, &sin6.sin6_addr, sizeof(ipv6_buf));
		ipv6 = ipv6_buf;
		is_lo = rw_msbx_is_loopback_ipv6(ipv6);
	} else {
		return 0;
	}
	if (!is_lo || !rw_msbx_is_jb_probe_port(port)) {
		return 0;
	}
	proc_t proc = current_proc();
	unsigned int valcat = CS_VALIDATION_CATEGORY_INVALID;
	if (proc == PROC_NULL || csproc_get_validation_category(proc, &valcat) != 0) {
		return 0;
	}
	if (rw_msbx_should_deny_app_connect(&minisandbox_state, (uint32_t)valcat,
	    fam, port, ipv4, ipv6, hakios_hide_jb_apps)) {
		if (rw_jb_diag_proc_matches(proc)) {
			rw_jb_diag_push_port('D', port);
		}
		return ECONNREFUSED;
	}
	return 0;
}

static int
minisandbox_iokit_check_filter_properties(__unused kauth_cred_t cred,
    __unused io_object_t entry)
{
	proc_t proc = current_proc();
	if (proc == PROC_NULL) {
		return 0;
	}
	if (rw_jb_diag_proc_matches(proc)) {
		return 1;
	}
	return (hakios_hide_jb_apps != 0u && rw_minimac_is_app_store_hidden(proc)) ? 1 : 0;
}

static int
minisandbox_iokit_check_get_property(__unused kauth_cred_t cred,
    __unused io_object_t entry, const char *name)
{
	if (name == NULL || name[0] == '\0') {
		return 0;
	}
	proc_t proc = current_proc();
	if (proc == PROC_NULL) {
		return 0;
	}
	if (hakios_hide_jb_apps != 0u && rw_msbx_is_hidden_iokit_prop(name)) {
		unsigned int valcat = CS_VALIDATION_CATEGORY_INVALID;
		if (csproc_get_validation_category(proc, &valcat) == 0 &&
		    rw_msbx_should_deny_iokit_prop(&minisandbox_state, (uint32_t)valcat,
		    name, hakios_hide_jb_apps)) {
			if (rw_jb_diag_proc_matches(proc)) {
				rw_jb_diag_push('I', 'D', name);
			}
			return EPERM;
		}
	}
	return 0;
}

static int
annibale_minimac_stats_sysctl SYSCTL_HANDLER_ARGS
{
	(void)oidp;
	(void)arg1;
	(void)arg2;
	char line[448];
	int n = snprintf(line, sizeof(line),
	    "log=%u img4_cons_deny=%llu img4_ba_deny=%llu app_no_plat=%llu app_valcat=%llu teamid_synth=%llu jb_hide=%llu jb_fork=%llu jb_wr=%llu jb_port=%llu jb_sysctl=%llu jb_rd=%llu jb_mnt=%llu jb_pi=%llu jb_amfi=%llu jb_iokit=%llu req_mask=0x%llx priv_deny=%u",
	    minisandbox_log_verbose != 0u ? 1u : 0u,
	    (unsigned long long)__atomic_load_n(&minisandbox_state.img4ConsoleDenied, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&minisandbox_state.img4BootargsDenied, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&minisandbox_state.appNoPlatformCount, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&minisandbox_state.appValCatCount, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&minisandbox_state.teamidSynthCount, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&minisandbox_state.jbHideCount, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&minisandbox_state.jbForkDenyCount, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&minisandbox_state.jbWriteDenyCount, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&minisandbox_state.jbPortDenyCount, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&minisandbox_state.jbSysctlDenyCount, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&minisandbox_state.jbReaddirDenyCount, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&minisandbox_state.jbMountHideCount, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&minisandbox_state.jbProcInfoDenyCount, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&minisandbox_state.jbAmfiParityCount, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&minisandbox_state.jbIokitDenyCount, __ATOMIC_RELAXED),
	    (unsigned long long)__atomic_load_n(&minisandbox_state.seenSyscallMask, __ATOMIC_RELAXED),
	    (unsigned int)__atomic_load_n(&minisandbox_state.privSeenCount, __ATOMIC_RELAXED));
	if (n < 0) {
		return EINVAL;
	}
	size_t outlen = ((size_t)n < sizeof(line)) ? (size_t)n + 1u : sizeof(line);
	return SYSCTL_OUT(req, line, outlen);
}

static SYSCTL_PROC(_kern_annibale, OID_AUTO, minimac_stats,
    CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, annibale_minimac_stats_sysctl, "A",
    "Annibale minimac/minisandbox non-PII App Store parity telemetry");

static int
annibale_jb_diag_comm_sysctl SYSCTL_HANDLER_ARGS
{
	(void)oidp;
	(void)arg1;
	(void)arg2;
	char cur[32];
	memcpy(cur, rw_jb_diag_comm, sizeof(cur));
	cur[sizeof(cur) - 1u] = '\0';
	int err = sysctl_handle_string(oidp, cur, sizeof(cur), req);
	if (err == 0 && req->newptr != USER_ADDR_NULL) {
		size_t n = strnlen(cur, sizeof(cur) - 1u);
		while (n > 0u && (cur[n - 1u] == '\n' || cur[n - 1u] == '\r' || cur[n - 1u] == ' ')) {
			cur[--n] = '\0';
		}
		if (n == 1u && cur[0] == '0') {
			cur[0] = '\0';
			n = 0u;
		}
		rw_jb_diag_lock();
		__atomic_store_n(&rw_jb_diag_enabled, 0u, __ATOMIC_RELEASE);
		memset(rw_jb_diag_ring, 0, sizeof(rw_jb_diag_ring));
		__atomic_store_n(&rw_jb_diag_count, 0u, __ATOMIC_RELEASE);
		__atomic_store_n(&rw_jb_diag_total, 0u, __ATOMIC_RELEASE);
		memset(rw_jb_diag2_ring, 0, sizeof(rw_jb_diag2_ring));
		__atomic_store_n(&rw_jb_diag2_count, 0u, __ATOMIC_RELEASE);
		__atomic_store_n(&rw_jb_diag2_total, 0u, __ATOMIC_RELEASE);
		memcpy(rw_jb_diag_comm, cur, sizeof(rw_jb_diag_comm));
		if (n > 0u) {
			__atomic_store_n(&rw_jb_diag_enabled, 1u, __ATOMIC_RELEASE);
		}
		rw_jb_diag_unlock();
	}
	return err;
}

static int
annibale_jb_diag_fmt_ring(struct sysctl_req *req, const char *label,
    char ring[RW_JB_DIAG_SLOTS][RW_JB_DIAG_ENTRY_LEN],
    uint32_t *cntp, uint32_t *totp)
{
	char out[1980];
	uint32_t cnt = __atomic_load_n(cntp, __ATOMIC_ACQUIRE);
	uint32_t tot = __atomic_load_n(totp, __ATOMIC_RELAXED);
	uint32_t shown = (cnt < RW_JB_DIAG_SLOTS) ? cnt : RW_JB_DIAG_SLOTS;
	int pos = snprintf(out, sizeof(out), "%s comm=%s uniq=%u tot=%u\n",
	    label,
	    rw_jb_diag_comm[0] != '\0' ? rw_jb_diag_comm : "<off>",
	    (unsigned int)cnt, (unsigned int)tot);
	if (pos < 0) {
		return EINVAL;
	}
	for (uint32_t i = 0u; i < shown && (size_t)pos + 4u < sizeof(out); i++) {
		int w = snprintf(out + pos, sizeof(out) - (size_t)pos, "%s\n", ring[i]);
		if (w <= 0) {
			break;
		}
		if ((size_t)pos + (size_t)w >= sizeof(out)) {
			pos = (int)sizeof(out) - 1;
			break;
		}
		pos += w;
	}
	return SYSCTL_OUT(req, out, (size_t)pos + 1u);
}

static int
annibale_jb_diag_log_sysctl SYSCTL_HANDLER_ARGS
{
	(void)oidp;
	(void)arg1;
	(void)arg2;
	return annibale_jb_diag_fmt_ring(req, "ringA", rw_jb_diag_ring,
	    &rw_jb_diag_count, &rw_jb_diag_total);
}

static int
annibale_jb_diag_log2_sysctl SYSCTL_HANDLER_ARGS
{
	(void)oidp;
	(void)arg1;
	(void)arg2;
	return annibale_jb_diag_fmt_ring(req, "ringB", rw_jb_diag2_ring,
	    &rw_jb_diag2_count, &rw_jb_diag2_total);
}

static SYSCTL_PROC(_kern_annibale, OID_AUTO, jb_diag_comm,
    CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, annibale_jb_diag_comm_sysctl, "A",
    "Annibale opt-in per-process jailbreak probe audit target comm (root-only)");

static SYSCTL_PROC(_kern_annibale, OID_AUTO, jb_diag_log,
    CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, annibale_jb_diag_log_sysctl, "A",
    "Annibale opt-in deduplicated high-signal jailbreak probe audit ring A");

static SYSCTL_PROC(_kern_annibale, OID_AUTO, jb_diag_log2,
    CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, annibale_jb_diag_log2_sysctl, "A",
    "Annibale opt-in deduplicated missing-path probe audit ring B");
