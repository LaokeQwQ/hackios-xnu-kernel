/*
 * Stand-ins for the two closed security policies user space cannot do
 * without: AMFI and the Sandbox. On a device they are kexts that register
 * MAC policies of those names; system software talks to them through
 * __mac_syscall() and relies on what they decide.
 *
 * Neither stand-in is a security mechanism. This kernel runs whatever it is
 * given (see libkern/amfi/miniamfi.c); these only give the answers the iOS
 * user space needs in order to run at all:
 *
 *   AMFI     The binaries of the operating system carry ad hoc signatures
 *            (no certificate chain); on a device AMFI finds their hashes
 *            in the trust cache and flags them as platform binaries.
 *            launchd panics if a system daemon is not one. There is no
 *            trust cache here, so every ad hoc signed binary is taken for
 *            a platform binary, except applications installed under
 *            /private/var/containers/Bundle that do not declare
 *            platform-application. Unsigned programs (our own) are not.
 *
 *   Sandbox  Every query (may this process look up that service?) is
 *            answered "allowed", and every request to apply a profile
 *            succeeds without applying anything. Container queries and
 *            file extension lifetimes retain their own checked objects.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/codesign.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/kpi_socket.h>
#include <sys/priv.h>
#include <sys/kauth.h>
#include <sys/proc_internal.h>
#include <sys/random.h>
#include <sys/socket.h>
#include <sys/sysctl.h>
#include <sys/ubc_internal.h>
#include <sys/vnode_internal.h>
#include <netinet/in.h>
#include <libkern/libkern.h>
#include <libkern/crypto/sha2.h>
#include <kern/startup.h>
#include <kern/task.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <os/refcnt.h>
#include <pexpert/pexpert.h>
#include <mach/vm_param.h>
#include <vm/vm_kern.h>
#include <vm/vm_map.h>
#if __has_include(<vm/vm_map_xnu.h>)
#include <vm/vm_map_xnu.h>                     /* xnu-12377: vm_map_copy_overwrite() */
#endif
#include <security/mac_framework.h>
#include <security/mac_policy.h>
#include "kern_minimac_policy.h"
#include "kern_minimac_parity.inc"

void minimac_policy_init(void);
extern void miniamfi_blob_entitlements_init(struct cs_blob *cs_blob);
extern kern_return_t miniamfi_osent_boolean(const void *os_entitlements, const char *name);

#define MINIAMFI_INSTALLED_BUNDLES      "/private/var/containers/Bundle/"
#define MINIAMFI_ROOTHIDE_PREFIX        "/private/var/containers/Bundle/Application/.jbroot-"
#define MINIAMFI_PLATFORM_APPLICATION   "platform-application"
#define MINIAMFI_NO_CONTAINER           "com.apple.private.security.no-container"
#define MINIAMFI_NO_SANDBOX             "com.apple.private.security.no-sandbox"
#define MINIAMFI_PERSONA_MGMT           "com.apple.private.persona-mgmt"

static bool
miniamfi_is_roothide_path(const char *path)
{
	const size_t plen = sizeof(MINIAMFI_ROOTHIDE_PREFIX) - 1;
	uint64_t val = 0;

	if (strncmp(path, MINIAMFI_ROOTHIDE_PREFIX, plen) != 0) {
		return false;
	}
	const char *hex = path + plen;
	for (size_t i = 0; i < 16; i++) {
		unsigned char c = (unsigned char)hex[i];
		unsigned int nib;
		if (c >= '0' && c <= '9') {
			nib = (unsigned int)(c - '0');
		} else if (c >= 'a' && c <= 'f') {
			nib = (unsigned int)(c - 'a' + 10);
		} else if (c >= 'A' && c <= 'F') {
			nib = (unsigned int)(c - 'A' + 10);
		} else {
			return false;
		}
		val = (val << 4) | nib;
	}
	if (hex[16] != '/' || val == 0) {
		return false;
	}
	uint8_t check = 0;
	for (int shift = 8; shift < 64; shift += 8) {
		check ^= (uint8_t)(val >> shift);
	}
	return check == (uint8_t)val;
}

/*
 * On a device the trust cache holds only the operating system's code, so an application
 * installed into the data volume is never a platform binary by its hash. Original TrollStore
 * signs such applications through the CoreTrust bypass, and only those that declare
 * platform-application (TrollStore and its root helper) run as platform binaries. Taking every
 * installed application for one gave it platform restrictions version 3 and the enhanced IPC
 * policy (imgact_setup_platform_restrictions(), ipc_policy_for_task()); under that policy a
 * crash reporter's task_set_exception_ports() without an identity-protected behavior is a fatal
 * EXC_GUARD (Weibo 16.11.0 is killed while its first scene is created).
 *
 * RootHide bootstraps reside under /private/var/containers/Bundle/Application/.jbroot-<16HEX>/,
 * and Procursus/OwnGoal tools signed with ldid carry CodeDirectory flags=0 (without CS_ADHOC).
 * Grant CS_PLATFORM_BINARY to RootHide bootstrap paths and signed binaries declaring
 * platform-application while keeping third-party UUID app containers non-platform.
 */
static int
miniamfi_vnode_check_signature(struct vnode *vp, __unused struct label *label, __unused cpu_type_t cpu_type,
    struct cs_blob *cs_blob, unsigned int *cs_flags, __unused unsigned int *signer_type, __unused int flags,
    __unused unsigned int platform, __unused char **fatal_failure_desc, __unused size_t *fatal_failure_desc_len)
{
	if (cs_blob == NULL) {
		return 0;
	}
	/*
	 * Accepting a signature marks the process as signed and its embedded
	 * entitlements as validated; populate csb_entitlements while tmp_blob
	 * is still mutable prior to RO-zone commit.
	 */
	*cs_flags |= CS_SIGNED | CS_ENTITLEMENTS_VALIDATED;
	if (cs_blob != cs_blob->csb_ro_addr && cs_blob->csb_entitlements == NULL) {
		miniamfi_blob_entitlements_init(cs_blob);
	}
	char *pathbuf = NULL;
	const char *vpath = NULL;
	bool installed_app = false;
	bool roothide = false;
	if (vp != NULL) {
		pathbuf = kalloc_data(MAXPATHLEN, Z_WAITOK);
		if (pathbuf != NULL) {
			int pathlen = MAXPATHLEN;
			if (vn_getpath(vp, pathbuf, &pathlen) == 0) {
				vpath = pathbuf;
				roothide = miniamfi_is_roothide_path(vpath);
				installed_app = !roothide &&
				    strncmp(vpath, MINIAMFI_INSTALLED_BUNDLES, sizeof(MINIAMFI_INSTALLED_BUNDLES) - 1) == 0;
			}
		}
	}
	void *entitlements = csblob_os_entitlements_get(cs_blob);
	bool wants_platform = (entitlements != NULL &&
	    miniamfi_osent_boolean(entitlements, MINIAMFI_PLATFORM_APPLICATION) == KERN_SUCCESS);
	bool jb_ent_exempt = (entitlements != NULL && (
	    miniamfi_osent_boolean(entitlements, MINIAMFI_NO_CONTAINER) == KERN_SUCCESS ||
	    miniamfi_osent_boolean(entitlements, MINIAMFI_NO_SANDBOX) == KERN_SUCCESS ||
	    miniamfi_osent_boolean(entitlements, MINIAMFI_PERSONA_MGMT) == KERN_SUCCESS));

	if (wants_platform || roothide) {
		*cs_flags |= CS_PLATFORM_BINARY;
	} else if ((*cs_flags & CS_ADHOC) != 0u) {
		bool strip_installed = installed_app && (miniamfi_app_no_platform != 0u);
		if (!strip_installed && rw_msbx_should_grant_platform_binary(&minisandbox_state,
		    *cs_flags, vpath, false, miniamfi_app_no_platform)) {
			*cs_flags |= CS_PLATFORM_BINARY;
		} else if (strip_installed) {
			(void)__atomic_add_fetch(&minisandbox_state.appNoPlatformCount, 1ULL, __ATOMIC_RELAXED);
		}
	}
	uint32_t valcat = rw_msbx_choose_validation_category_ex(&minisandbox_state,
	    (*cs_flags & CS_PLATFORM_BINARY) != 0u, vpath, jb_ent_exempt);
	if (valcat != RW_MSBX_VALCAT_INVALID) {
		(void)csblob_set_validation_category(cs_blob, valcat);
	}
	if (pathbuf != NULL) {
		kfree_data(pathbuf, MAXPATHLEN);
	}
	return 0;
}

/*
 * Security.framework SecTaskEntitlementsValidated checks either
 * (CS_VALID | CS_KILL | CS_ENTITLEMENTS_VALIDATED) or
 * (CS_DEBUGGED | CS_ENTITLEMENTS_VALIDATED), and csops entitlement queries
 * require (CS_VALID | CS_DEBUGGED). CS_KILL would make cs_invalid_page() kill
 * the process at the first page that fails validation; CS_DEBUGGED is the flag
 * XNU itself gives a process allowed to run with invalid pages
 * (cs_allow_invalid()) and satisfies the same checks. It is set from the
 * launch-constraints hook, which process_signature() calls right after it
 * installs the new image's flags, before posix_spawn() returns to the spawner.
 */
static void
miniamfi_mark_entitlements_usable(proc_t p)
{
	if (p == PROC_NULL) {
		return;
	}
	proc_lock(p);
	if ((proc_getcsflags(p) & CS_ENTITLEMENTS_VALIDATED) != 0) {
		proc_csflags_set(p, CS_DEBUGGED);
	}
	proc_unlock(p);
}

static int
miniamfi_proc_check_launch_constraints(proc_t curr_p, __unused pid_t original_parent_id,
    __unused pid_t responsible_pid, __unused void *macpolicyattr, __unused size_t macpolicyattrlen,
    __unused launch_constraint_data_t lcd, __unused char **fatal_failure_desc,
    __unused size_t *fatal_failure_desc_len)
{
	miniamfi_mark_entitlements_usable(curr_p);
	return 0;
}

/*
 * dyld asks AMFI what it may do for the process it is starting (request 0x5a, "check dyld
 * policy"): the argument is { flags in, pointer to flags out }. Everything is allowed --
 * @paths, the DYLD_* variables, inserted libraries and interposing -- which is what lets
 * our own library be loaded into stock daemons (DYLD_INSERT_LIBRARIES).
 */
#define AMFI_SYSCALL_CHECK_DYLD_POLICY  0x5a
/* Bit 8 permits development variables, including iOS 26's OS_ACTIVITY_DT_MODE. */
#define AMFI_DYLD_OUTPUT_ALLOW_ALL      0x1ffULL

/*
 * Request 0x60, "query boot-arg state" (amfi_interface_query_bootarg_state() in libamfi): the
 * argument points to 64 bits of flags, one for each boot-arg that switches a part of AMFI off
 * (amfi_get_out_of_my_way and its kin). ExtensionKit asks, and unless one of the bits 0x86 is set
 * it wants the signature of the system's table of extension points
 * (/System/Library/xpc/extensions.plist.sig) verified by AMFI's IOKit service. There is no such
 * service here ("Unable to find AMFI"); the table is then not read and LaunchServices knows no
 * extension point: every application extension is refused when the applications are registered
 * ("does not correspond to a known extension point"), pkd cannot make a record for any extension
 * point, and Shortcuts dies on a nil one. Nothing is enforced by this kernel, so that is what it
 * says. (Which of the three bits stands for which boot-arg is not known; ExtensionKit takes any
 * of them.)
 */
#define AMFI_SYSCALL_QUERY_BOOTARG_STATE 0x60
#define AMFI_BOOTARG_STATE_NOT_ENFORCING 0x86ULL

/*
 * iOS 26 libxpc uses request 0x66 for lightweight code requirements. A syscall
 * error and a match result are separate: error_code 0 means MATCH, 5 means an
 * invalid request. MiniAMFI accepts readable constraints without interpreting
 * them, consistent with its existing non-enforcing policy.
 */
#define AMFI_SYSCALL_MATCH_CONSTRAINT 0x66
#define AMFI_CONSTRAINT_INVALID 5

struct miniamfi_constraint_args {
	uint32_t audit_token[8];
	user_addr_t constraint;
	uint32_t constraint_size;
	uint32_t padding0;
	user_addr_t result;
	uint32_t result_size;
	uint32_t padding1;
};

struct miniamfi_constraint_result {
	uint32_t error_code;
	char diagnostic[0x400];
};

_Static_assert(sizeof(struct miniamfi_constraint_args) == 0x40, "AMFI request 0x66 ABI");
_Static_assert(sizeof(struct miniamfi_constraint_result) == 0x404, "AMFI match result ABI");

static int
miniamfi_match_constraint(user_addr_t arg)
{
	struct miniamfi_constraint_args args;
	struct miniamfi_constraint_result result = { .error_code = AMFI_CONSTRAINT_INVALID };
	uint8_t scratch[256];
	int error = copyin(arg, &args, sizeof(args));
	if (error) {
		return error;
	}
	if (!args.result) {
		return EFAULT;
	}
	if (args.result_size < sizeof(result.error_code)) {
		return EINVAL;
	}
	/* Preserve a non-MATCH result if validation or a later copy fails. */
	error = copyout(&result.error_code, args.result, sizeof(result.error_code));
	if (error || args.result_size != sizeof(result)) {
		return error;
	}
	error = copyout(result.diagnostic, args.result + sizeof(result.error_code), sizeof(result.diagnostic));
	if (error) {
		return error;
	}
	if (!args.constraint || !args.constraint_size || args.constraint_size > 0x4000) {
		return 0;
	}
	if (args.constraint > UINT64_MAX - args.constraint_size) {
		return EFAULT;
	}
	for (uint32_t offset = 0; offset < args.constraint_size;) {
		size_t count = MIN(sizeof(scratch), args.constraint_size - offset);
		error = copyin(args.constraint + offset, scratch, count);
		if (error) {
			return error;
		}
		offset += (uint32_t)count;
	}
	/* The diagnostic bytes were cleared before reading the constraint. */
	result.error_code = 0;
	return copyout(&result.error_code, args.result, sizeof(result.error_code));
}

static int
miniamfi_policy_syscall(struct proc *p, int call, user_addr_t arg)
{
	struct {
		uint64_t input_flags;
		user_addr_t output_flags;
	} args;
	unsigned int valcat = CS_VALIDATION_CATEGORY_INVALID;
	if (p != PROC_NULL && hakios_hide_jb_apps != 0u) {
		(void)csproc_get_validation_category(p, &valcat);
	}
	uint64_t flags = rw_msbx_amfi_dyld_policy_flags(&minisandbox_state, (uint32_t)valcat, hakios_hide_jb_apps);
	uint64_t state = rw_msbx_amfi_bootarg_state(&minisandbox_state, (uint32_t)valcat, hakios_hide_jb_apps);
	int error;

	if (call == AMFI_SYSCALL_MATCH_CONSTRAINT) {
		return miniamfi_match_constraint(arg);
	}
	if (call == AMFI_SYSCALL_QUERY_BOOTARG_STATE) {
		if (rw_jb_diag_proc_matches(p)) {
			rw_jb_diag_push('A', state == 0ULL ? '0' : 'P', "query_bootarg_0x60");
		}
		return copyout(&state, arg, sizeof(state));
	}
	if (call != AMFI_SYSCALL_CHECK_DYLD_POLICY) {
		return ENOPOLICY;               /* what user space got before there was a handler */
	}
	if (rw_jb_diag_proc_matches(p)) {
		rw_jb_diag_push('A', flags == 0x001ULL ? '1' : 'P', "dyld_policy_0x5a");
	}
	error = copyin(arg, &args, sizeof(args));
	if (error == 0) {
		error = copyout(&flags, args.output_flags, sizeof(flags));
	}
	return error;
}

static const struct mac_policy_ops miniamfi_ops = {
	.mpo_vnode_check_signature = miniamfi_vnode_check_signature,
	.mpo_proc_check_launch_constraints = miniamfi_proc_check_launch_constraints,
	.mpo_policy_syscall = miniamfi_policy_syscall,
};

SECURITY_READ_ONLY_LATE(static struct mac_policy_conf) miniamfi_conf = {
	.mpc_name = "AMFI",
	.mpc_fullname = "Apple Mobile File Integrity (stand-in)",
	.mpc_ops = &miniamfi_ops,
};
SECURITY_READ_ONLY_LATE(static mac_policy_handle_t) miniamfi_handle;

extern kern_return_t miniamfi_entitlement_boolean(struct proc *proc, const char *name);
extern bool miniamfi_entitlement_present(struct proc *proc, const char *name);

#include "kern_minisandbox_container.inc"
#include "kern_minisandbox_extension.inc"

/* Query the credential's container, then the exec environment for older launchers. */
#define SANDBOX_SYSCALL_CHECK           2
#define SANDBOX_CHECK_PIDVERSION_FLAG   0x40000000ULL
#define SANDBOX_SYSCALL_CONTAINER_PATH  4
#define SANDBOX_CONTAINER_VARIABLE      "CFFIXED_USER_HOME="

/*
 * libsystem_sandbox passes syscall 2 for both operation queries (operation != 0)
 * and sandboxed-state queries (operation == 0, SANDBOX_FILTER_NONE). Operation
 * checks stay allowed (0); state queries report 1 for processes with a container
 * label or a Seatbelt profile entitlement (e.g. BlastDoor XPC services).
 */
struct minisandbox_check_args {
	user_addr_t result;
	int64_t     pid;
	user_addr_t operation;
	uint64_t    filter_type;
	uint64_t    filter_arg;
	uint64_t    flags;
	uint64_t    pidversion;
};

_Static_assert(sizeof(struct minisandbox_check_args) == 0x38, "Sandbox request 2 ABI");

static bool
minisandbox_proc_is_sandboxed(proc_t target)
{
	kauth_cred_t cred = kauth_cred_proc_ref(target);
	bool sandboxed = minisandbox_cred_container(cred) != NULL;
	kauth_cred_unref(&cred);
	if (sandboxed) {
		return true;
	}
	return miniamfi_entitlement_present(target, "com.apple.private.sandbox.profile:embedded") ||
	    miniamfi_entitlement_present(target, "com.apple.private.sandbox.profile") ||
	    miniamfi_entitlement_present(target, "seatbelt-profiles");
}

static int
minisandbox_check(user_addr_t arg)
{
	struct minisandbox_check_args args;
	uint64_t sandboxed;
	proc_t target;
	unsigned int valcat = CS_VALIDATION_CATEGORY_INVALID;
	bool is_self = false;
	int error;

	error = copyin(arg, &args, sizeof(args));
	if (error) {
		return error;
	}
	if (args.operation != 0) {
		uint64_t check_res = 0ULL;
		if (hakios_hide_jb_apps != 0u && args.result != 0 &&
		    args.pid > 0 && args.pid <= INT_MAX) {
			target = proc_find((pid_t)args.pid);
			if (target != PROC_NULL) {
				bool pidver_ok = ((args.flags & SANDBOX_CHECK_PIDVERSION_FLAG) == 0 ||
				    (uint64_t)proc_pidversion(target) == args.pidversion);
				is_self = (target == current_proc());
				if (pidver_ok) {
					(void)csproc_get_validation_category(target, &valcat);
				}
				proc_rele(target);
				if (pidver_ok && valcat == CS_VALIDATION_CATEGORY_APP_STORE) {
					char opbuf[32];
					size_t oplen = 0;
					opbuf[0] = '\0';
					if (copyinstr(args.operation, opbuf, sizeof(opbuf), &oplen) == 0 &&
					    rw_msbx_sandbox_check_should_deny((uint32_t)valcat, opbuf,
					    is_self, hakios_hide_jb_apps)) {
						check_res = 1ULL;
					}
				}
			}
		}
		if (args.result != 0) {
			(void)copyout(&check_res, args.result, sizeof(check_res));
		}
		return 0;
	}
	if (!args.result) {
		return EFAULT;
	}
	if (args.pid <= 0 || args.pid > INT_MAX) {
		return ESRCH;
	}
	target = proc_find((pid_t)args.pid);
	if (target == PROC_NULL) {
		return ESRCH;
	}
	if ((args.flags & SANDBOX_CHECK_PIDVERSION_FLAG) != 0 &&
	    (uint64_t)proc_pidversion(target) != args.pidversion) {
		proc_rele(target);
		return ESRCH;
	}
	is_self = (target == current_proc());
	if (hakios_hide_jb_apps != 0u) {
		(void)csproc_get_validation_category(target, &valcat);
	}
	sandboxed = (minisandbox_proc_is_sandboxed(target) ||
	    rw_msbx_sandbox_check_should_deny((uint32_t)valcat, NULL, is_self, hakios_hide_jb_apps)) ? 1ULL : 0ULL;
	proc_rele(target);
	return copyout(&sandboxed, args.result, sizeof(sandboxed));
}

static int
minisandbox_container_path(user_addr_t arg)
{
	struct {
		int64_t     pid;
		uint64_t    pidversion;
		user_addr_t buffer;
		user_size_t size;
		uint64_t    check_pidversion;
	} args;
	const size_t prefix_len = sizeof(SANDBOX_CONTAINER_VARIABLE) - 1;
	proc_t p;
	task_t task;
	vm_map_t map;
	vm_map_copy_t copy = NULL;
	vm_offset_t strings = 0;
	vm_size_t strings_size;
	user_addr_t user_stack;
	size_t argslen, len;
	const char *s, *end;
	int error;

	error = copyin(arg, &args, sizeof(args));
	if (error) {
		return error;
	}
	p = proc_find((int)args.pid);
	if (p == PROC_NULL) {
		return ESRCH;
	}
	if (args.check_pidversion && (uint64_t)proc_pidversion(p) != args.pidversion) {
		proc_rele(p);
		return ESRCH;
	}
	bool found;
	error = minisandbox_label_container_path(p, args.buffer, args.size, &found);
	if (found) {
		proc_rele(p);
		return error;
	}
	user_stack = p->user_stack;
	argslen = p->p_argslen;
	task = proc_task(p);
	if (user_stack == 0 || argslen == 0 || task == TASK_NULL) {
		proc_rele(p);
		return EPERM;
	}
	/* the same way as sysctl_procargsx(): the task keeps the map alive once the process is let go */
	task_reference(task);
	proc_rele(p);
	map = get_task_map_reference(task);
	task_deallocate(task);
	if (map == VM_MAP_NULL) {
		return EPERM;
	}
	strings_size = vm_map_round_page(argslen, vm_map_page_mask(map));
	if (kmem_alloc(kernel_map, &strings, strings_size, KMA_DATA | KMA_ZERO, VM_KERN_MEMORY_BSD) != KERN_SUCCESS) {
		vm_map_deallocate(map);
		return ENOMEM;
	}
	if (vm_map_copyin(map, (vm_map_address_t)(user_stack - strings_size), strings_size, FALSE, &copy) != KERN_SUCCESS) {
		copy = NULL;
	}
	vm_map_deallocate(map);
	if (copy == NULL || vm_map_copy_overwrite(kernel_map, strings, copy, strings_size, FALSE) != KERN_SUCCESS) {
		if (copy != NULL) {
			vm_map_copy_discard(copy);
		}
		kmem_free(kernel_map, strings, strings_size);
		return EPERM;                   /* the process is on its way out, or has unmapped its own stack */
	}

	error = EPERM;
	end = (const char *)(strings + strings_size);
	for (s = end - argslen; s < end; s += len + 1) {
		len = strnlen(s, end - s);
		if (len > prefix_len && s + len < end && strncmp(s, SANDBOX_CONTAINER_VARIABLE, prefix_len) == 0) {
			s += prefix_len;
			len -= prefix_len;
			error = len < args.size ? copyout(s, args.buffer, len + 1) : ENAMETOOLONG;
			break;
		}
	}
	kmem_free(kernel_map, strings, strings_size);
	return error;
}

static int
minisandbox_policy_syscall(struct proc *p, int call, user_addr_t arg)
{
	if (rw_msbx_record_syscall_first_seen(&minisandbox_state, call, minisandbox_log_verbose)) {
		printf("minisandbox: request %d (first seen from %s[%d]): %s\n", call, p->p_comm, proc_getpid(p),
		    call == SANDBOX_SYSCALL_CHECK ||
		    (call >= SANDBOX_SYSCALL_CONTAINER_PATH && call <= SANDBOX_SYSCALL_EXTENSION_RELEASE) ? "answered" : "allowed");
	}
	if (call == SANDBOX_SYSCALL_CHECK) {
		return minisandbox_check(arg);
	}
	if (call == SANDBOX_SYSCALL_EXTENSION_ISSUE) {
		return minisandbox_extension_issue(p, arg);
	}
	if (call == SANDBOX_SYSCALL_EXTENSION_CONSUME) {
		return minisandbox_extension_consume(p, arg);
	}
	if (call == SANDBOX_SYSCALL_EXTENSION_RELEASE) {
		return minisandbox_extension_release(p, arg);
	}
	if (call == SANDBOX_SYSCALL_EXTENSION_RELEASE_DETECT) {
		return ENOTSUP;
	}
	if (call == SANDBOX_SYSCALL_SET_CONTAINER_PATH) {
		return minisandbox_set_container_path(p, arg);
	}
	if (call == SANDBOX_SYSCALL_CONTAINER_PATH) {
		return minisandbox_container_path(arg);
	}
	return 0;
}

/*
 * Privileges for processes that are not root. On a device the sandbox hands them out by
 * entitlement: a privilege is granted to a process whose code signature has the entitlement
 * that goes with it. The table is the same pairing: the names are the entitlements iOS's own
 * programs carry for them (dasd "vm-pressure-level", symptomsd and aggregated
 * com.apple.private.network.statistics, mediaserverd and mDNSResponder
 * com.apple.private.network.socket-delegate -- without which NECP said "does not hold the
 * necessary entitlement to delegate network traffic" -- and so on).
 *
 * That NECP line is worth knowing for what it is NOT: it costs nothing. The macro that prints it
 * (bsd/net/necp.c, NECP_VERIFY_DELEGATION_ENTITLEMENT) only breaks out of the parameter it was
 * reading, so the delegation is dropped and the policy is matched against the caller itself; no
 * error is returned and no connection is refused. A session where trustd prints it four hundred
 * times is a session where trustd's own connections all go through. A stock iPhone prints it too.
 * It is noise, not a wall -- do not go looking for a daemon's missing network behind it.
 *
 *   PRIV_WORK_INTERVAL    is granted to every process, entitlement or not: telling the scheduler
 *                         about the work of drawing a frame. UIKit does it as soon as anything
 *                         scrolls, and takes a refusal for a programming error ("Failed to create
 *                         work interval"): SpringBoard died of it on the first swipe between
 *                         pages of the home screen.
 *
 * Whatever is refused is said once, to learn what there is. Boot-arg privs=0: only
 * PRIV_WORK_INTERVAL, as before.
 */

static const struct {
	int priv;
	const char *entitlement;
} minisandbox_privileges[] = {
	{ PRIV_PROC_UUID_POLICY, "com.apple.private.kernel.uuid-policy" },
	{ PRIV_GLOBAL_PROC_INFO, "com.apple.private.kernel.global-proc-info" },
	{ PRIV_SYSTEM_OVERRIDE, "com.apple.private.kernel.system-override" },
	{ PRIV_HW_DEBUG_DATA, "com.apple.private.kernel.hw-debug-data" },
	{ PRIV_SELECTIVE_FORCED_IDLE, "com.apple.private.kernel.selective-forced-idle" },
	{ PRIV_DARKBOOT, "com.apple.private.kernel.darkboot" },
	{ PRIV_AUDIO_LATENCY, "com.apple.private.kernel.audio_latency" },
	{ PRIV_KTRACE_BACKGROUND, "com.apple.private.kernel.ktrace-background" },
	{ PRIV_SETPRIORITY_DARWIN_ROLE, "com.apple.private.kernel.setpriority-darwin-role" },
	{ PRIV_PACKAGE_EXTENSIONS, "com.apple.private.kernel.set-package-extensions" },
	{ PRIV_TRIM_ACTIVE_FILE, "com.apple.private.apfs.trim-active-file" },
	{ PRIV_PROC_CPUMON_OVERRIDE, "com.apple.private.kernel.override-cpumon" },
	{ PRIV_VM_PRESSURE, "vm-pressure-level" },
	{ PRIV_VM_JETSAM, "com.apple.private.kernel.jetsam" },
	{ PRIV_NET_PRIVILEGED_TRAFFIC_CLASS, "com.apple.private.network.privileged-traffic-class" },
	{ PRIV_NET_PRIVILEGED_SOCKET_DELEGATE, "com.apple.private.network.socket-delegate" },
	{ PRIV_NET_INTERFACE_CONTROL, "com.apple.private.network.interface-control" },
	{ PRIV_NET_PRIVILEGED_NETWORK_STATISTICS, "com.apple.private.network.statistics" },
	{ PRIV_NET_PRIVILEGED_NECP_POLICIES, "com.apple.private.necp.policies" },
	{ PRIV_NET_RESTRICTED_AWDL, "com.apple.private.network.awdl.restricted" },
	{ PRIV_NET_QOSMARKING_POLICY_OVERRIDE, "com.apple.private.network.qos-marking-policy-override" },
	{ PRIV_NET_RESTRICTED_MULTIPATH_EXTENDED, "com.apple.developer.networking.multipath_extended" },
	{ PRIV_NET_RESTRICTED_ROUTE_NC_READ, "com.apple.developer.networking.route_nc_read" },
	{ PRIV_NET_VALIDATED_RESOLVER, "com.apple.private.validated-resolver" },
	{ PRIV_NET_CUSTOM_PROTOCOL, "com.apple.developer.networking.custom-protocol" },
	{ PRIV_NET_PRIVILEGED_NECP_DROP_ALL_BYPASS, "com.apple.private.necp.drop_all_bypass" },
	{ PRIV_NET_PRIVILEGED_IPSEC_WAKE_PACKET, "com.apple.private.network.ipsec-wake-packet" },
	{ PRIV_NETINET_RESERVEDPORT, "com.apple.private.network.reserved-port" },
	{ PRIV_NETINET_TCP_KA_OFFLOAD, "com.apple.developer.networking.tcp_ka_offload" },
	{ PRIV_SKYWALK_REGISTER_USER_PIPE, "com.apple.private.skywalk.register-user-pipe" },
	{ PRIV_SKYWALK_REGISTER_KERNEL_PIPE, "com.apple.private.skywalk.register-kernel-pipe" },
	{ PRIV_SKYWALK_REGISTER_NET_IF, "com.apple.private.skywalk.register-net-if" },
	{ PRIV_SKYWALK_REGISTER_FLOW_SWITCH, "com.apple.private.skywalk.register-flow-switch" },
	{ PRIV_SKYWALK_OBSERVE_ALL, "com.apple.private.skywalk.observe-all" },
	{ PRIV_SKYWALK_OBSERVE_STATS, "com.apple.private.skywalk.observe-stats" },
	{ PRIV_VFS_OPEN_BY_ID, "com.apple.private.vfs.open-by-id" },
	{ PRIV_VFS_MOVE_DATA_EXTENTS, "com.apple.private.vfs.move-data-extents" },
	{ PRIV_VFS_SNAPSHOT, "com.apple.private.vfs.snapshot" },
	{ PRIV_VFS_DATALESS_RESOLVER, "com.apple.private.vfs.dataless-resolver" },
	{ PRIV_VFS_SETSIZE, "com.apple.private.vfs.setsize" },
};
static TUNABLE(uint32_t, minisandbox_by_entitlement, "privs", 1);

static int
minisandbox_priv_grant(kauth_cred_t cred, int priv)
{
	proc_t proc = current_proc();

	if (priv == PRIV_WORK_INTERVAL) {
		return 0;
	}
	if (priv == PRIV_GLOBAL_PROC_INFO && hakios_hide_jb_apps != 0u && proc != PROC_NULL) {
		unsigned int valcat = CS_VALIDATION_CATEGORY_INVALID;
		if (csproc_get_validation_category(proc, &valcat) == 0 &&
		    rw_msbx_should_deny_app_global_proc_info(&minisandbox_state, (uint32_t)valcat,
		    hakios_hide_jb_apps)) {
			if (rw_jb_diag_proc_matches(proc)) {
				rw_jb_diag_push('P', 'D', "PRIV_GLOBAL_PROC_INFO");
			}
			return EPERM;
		}
	}
	/* (the entitlements are the current process's: only for a question about its own credential) */
	for (unsigned i = 0; minisandbox_by_entitlement && cred == kauth_cred_get() &&
	    i < sizeof(minisandbox_privileges) / sizeof(minisandbox_privileges[0]); i++) {
		if (minisandbox_privileges[i].priv == priv) {
			if (miniamfi_entitlement_boolean(proc, minisandbox_privileges[i].entitlement) == KERN_SUCCESS) {
				return 0;
			}
			break;
		}
	}
	if (rw_msbx_record_priv_refused(&minisandbox_state, (int32_t)priv)) {
		printf("minisandbox: privilege %d refused to %s[%d] (first time)\n", priv, proc->p_comm,
		    proc_getpid(proc));
	}
	return EPERM;
}

static const struct mac_policy_ops minisandbox_ops = {
	.mpo_policy_syscall = minisandbox_policy_syscall,
	.mpo_system_check_sysctlbyname = minisandbox_system_check_sysctlbyname,
	.mpo_priv_grant = minisandbox_priv_grant,
	.mpo_proc_check_fork = minisandbox_proc_check_fork,
	.mpo_socket_check_connect = minisandbox_socket_check_connect,
	.mpo_vnode_check_open = minisandbox_vnode_check_open,
	.mpo_vnode_check_create = minisandbox_vnode_check_create,
	.mpo_vnode_check_access = minisandbox_vnode_check_access,
	.mpo_vnode_check_readdir = minisandbox_vnode_check_readdir,
	.mpo_iokit_check_filter_properties = minisandbox_iokit_check_filter_properties,
	.mpo_iokit_check_get_property = minisandbox_iokit_check_get_property,
	.mpo_cred_label_destroy = minisandbox_label_destroy,
	.mpo_cred_label_associate = minisandbox_label_associate,
	.mpo_cred_label_associate_fork = minisandbox_extension_fork,
	.mpo_cred_check_label_update_execve = minisandbox_check_exec,
	.mpo_cred_label_update_execve = minisandbox_update_exec,
	.mpo_proc_notify_exec_complete = minisandbox_extension_exec_complete,
	.mpo_proc_notify_exit = minisandbox_extension_exit,
};

SECURITY_READ_ONLY_LATE(static struct mac_policy_conf) minisandbox_conf = {
	.mpc_name = "Sandbox",
	.mpc_fullname = "Seatbelt sandbox policy (stand-in)",
	.mpc_ops = &minisandbox_ops,
	.mpc_field_off = &minisandbox_slot,
};
SECURITY_READ_ONLY_LATE(static mac_policy_handle_t) minisandbox_handle;

/* Called from kernel_bootstrap_thread() once the MAC framework is up. */
void
minimac_policy_init(void)
{
	mac_policy_register(&miniamfi_conf, &miniamfi_handle, NULL);
	mac_policy_register(&minisandbox_conf, &minisandbox_handle, NULL);
}
