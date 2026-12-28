/*
 * MiniAKSV2Storage.h: XNU kernel VFS, HWKM, clock, biometry, and boot-arg
 * adapters for MiniAKSV2Runtime.h (S23 Stage 3).
 *
 * All VFS and HWKM operations MUST run strictly outside gAKSLock.
 */
#ifndef _IOKIT_MINIAKSV2STORAGE_H
#define _IOKIT_MINIAKSV2STORAGE_H

#include <pexpert/pexpert.h>
#include <sys/fcntl.h>
#include <sys/mount.h>
#include <sys/uio.h>
#include <sys/vnode.h>
#include <sys/vnode_if.h>
#include <kern/clock.h>
#include "../../bsd/sys/annibale_fp.h"
#include "../../bsd/sys/annibale_hwkm.h"
#include "MiniAKSV2Runtime.h"

extern "C" {
extern int unlink1(vfs_context_t, vnode_t, user_addr_t, enum uio_seg, int);
}

static bool
aksAes256Block(bool encrypt, const uint8_t key[32], const uint8_t in[16], uint8_t out[16])
{
	alignas(16) struct mc_aes_key sched;
	ccecb_ctx * ctx = (ccecb_ctx *)(void *)&sched;
	const struct ccmode_ecb * mode = encrypt ? &mc_aes_ecb_encrypt : &mc_aes_ecb_decrypt;
	if (mode->init(mode, ctx, 32u, key) != 0) {
		mini_aks_zero(&sched, sizeof(sched));
		return false;
	}
	if (mc_ce_has_aes() && !ml_at_interrupt_context()) {
		struct mc_fpu_state fpu;
		kernel_fpu_begin(&fpu);
		if (encrypt) {
			mc_ce_aes_encrypt_block(&sched, in, out);
		} else {
			mc_ce_aes_decrypt_block(&sched, in, out);
		}
		kernel_fpu_end(&fpu);
		mini_aks_zero(&fpu, sizeof(fpu));
	} else {
		mode->ecb(ctx, 1u, in, out);
	}
	mini_aks_zero(&sched, sizeof(sched));
	return true;
}

static bool
aksAes256EncryptBlock(void * ctx __unused, const uint8_t key[32], const uint8_t in[16], uint8_t out[16])
{
	return aksAes256Block(true, key, in, out);
}

static bool
aksAes256DecryptBlock(void * ctx __unused, const uint8_t key[32], const uint8_t in[16], uint8_t out[16])
{
	return aksAes256Block(false, key, in, out);
}

static const MiniAKSAes256BlockOps gAKSAesOps = {
	.ctx = NULL,
	.encrypt_block = aksAes256EncryptBlock,
	.decrypt_block = aksAes256DecryptBlock,
};

namespace MiniAKSV2Plat {

static bool
splitParentAndBase(const char *path, char *dir_out, size_t dir_cap, const char **base_out)
{
	if (path == NULL || dir_out == NULL || base_out == NULL) {
		return false;
	}
	const char *slash = strrchr(path, '/');
	if (slash == NULL || slash == path || slash[1] == '\0') {
		return false;
	}
	size_t dlen = (size_t)(slash - path);
	if (dlen + 1u > dir_cap) {
		return false;
	}
	memcpy(dir_out, path, dlen);
	dir_out[dlen] = '\0';
	*base_out = slash + 1;
	return true;
}

static bool
lookupVerifiedDir(const char *dir_path, vnode_t *dvp_out, vfs_context_t ctx)
{
	vnode_t dvp = NULLVP;
	if (vnode_lookup(dir_path, VNODE_LOOKUP_NOFOLLOW_ANY, &dvp, ctx) != 0) {
		return false;
	}
	if (!vnode_isdir(dvp)) {
		vnode_put(dvp);
		return false;
	}
	/* Mirrors and active marker in /private/var require the mounted Data volume root. */
	if (strcmp(dir_path, "/private/var") == 0 && !vnode_isvroot(dvp)) {
		vnode_put(dvp);
		return false;
	}
	*dvp_out = dvp;
	return true;
}

static bool
writeTmpSync(void *ctx_arg __unused, const char *tmp_path, const uint8_t *data, size_t len)
{
	if (tmp_path == NULL || data == NULL || len == 0 || len > 4096u) {
		return false;
	}
	char dir_path[128];
	const char *base = NULL;
	if (!splitParentAndBase(tmp_path, dir_path, sizeof(dir_path), &base)) {
		return false;
	}
	vfs_context_t ctx = vfs_context_kernel();
	vnode_t dvp = NULLVP;
	if (!lookupVerifiedDir(dir_path, &dvp, ctx)) {
		return false;
	}
	(void)unlink1(ctx, NULLVP, CAST_USER_ADDR_T(tmp_path), UIO_SYSSPACE, 0);

	vnode_t vp = NULLVP;
	int err = vnode_open(tmp_path, FWRITE | O_CREAT | O_EXCL | O_NONBLOCK, 0600,
	    VNODE_LOOKUP_NOFOLLOW_ANY, &vp, ctx);
	if (err == 0) {
		if (!vnode_isreg(vp) || vnode_mount(vp) != vnode_mount(dvp)) {
			err = EACCES;
		} else {
			int resid = 0;
			err = vn_rdwr(UIO_WRITE, vp, __DECONST(caddr_t, data), (int)len, 0,
			    UIO_SYSSPACE, IO_SYNC | IO_UNIT, vfs_context_ucred(ctx), &resid,
			    vfs_context_proc(ctx));
			if (err == 0 && resid != 0) {
				err = EIO;
			}
			if (err == 0) {
				err = VNOP_FSYNC(vp, MNT_WAIT, ctx);
			}
		}
		int cerr = vnode_close(vp, FWRITE, ctx);
		if (err == 0) {
			err = cerr;
		}
	}
	vnode_put(dvp);
	return err == 0;
}

static bool
renameDirSync(void *ctx_arg __unused, const char *src_path, const char *dst_path)
{
	char src_dir[128], dst_dir[128];
	const char *src_base = NULL, *dst_base = NULL;
	if (!splitParentAndBase(src_path, src_dir, sizeof(src_dir), &src_base) ||
	    !splitParentAndBase(dst_path, dst_dir, sizeof(dst_dir), &dst_base) ||
	    strcmp(src_dir, dst_dir) != 0) {
		return false;
	}
	vfs_context_t ctx = vfs_context_kernel();
	vnode_t dvp = NULLVP;
	if (!lookupVerifiedDir(src_dir, &dvp, ctx)) {
		return false;
	}
	vnode_t fvp = NULLVP, tvp = NULLVP;
	int err = vnode_lookup(src_path, VNODE_LOOKUP_NOFOLLOW_ANY, &fvp, ctx);
	if (err == 0 && (!vnode_isreg(fvp) || vnode_mount(fvp) != vnode_mount(dvp))) {
		err = EACCES;
	}
	if (err == 0) {
		int terr = vnode_lookup(dst_path, VNODE_LOOKUP_NOFOLLOW_ANY, &tvp, ctx);
		if (terr == ENOENT) {
			tvp = NULLVP;
		} else if (terr != 0) {
			err = terr;
		} else if (!vnode_isreg(tvp) || vnode_mount(tvp) != vnode_mount(dvp)) {
			err = EACCES;
		}
	}
	if (err == 0) {
		struct componentname fcnd;
		struct componentname tcnd;
		memset(&fcnd, 0, sizeof(fcnd));
		memset(&tcnd, 0, sizeof(tcnd));
		size_t flen = strlen(src_base);
		size_t tlen = strlen(dst_base);
		fcnd.cn_nameiop = DELETE;
		fcnd.cn_pnbuf = __DECONST(char *, src_base);
		fcnd.cn_pnlen = (int)(flen + 1u);
		fcnd.cn_nameptr = __DECONST(char *, src_base);
		fcnd.cn_namelen = (int)flen;
		tcnd.cn_nameiop = RENAME;
		tcnd.cn_pnbuf = __DECONST(char *, dst_base);
		tcnd.cn_pnlen = (int)(tlen + 1u);
		tcnd.cn_nameptr = __DECONST(char *, dst_base);
		tcnd.cn_namelen = (int)tlen;

		err = VNOP_RENAME(dvp, fvp, &fcnd, dvp, tvp, &tcnd, ctx);
		if (err == 0) {
			err = VNOP_FSYNC(dvp, MNT_WAIT, ctx);
		}
	}
	if (tvp != NULLVP) {
		vnode_put(tvp);
	}
	if (fvp != NULLVP) {
		vnode_put(fvp);
	}
	vnode_put(dvp);
	return err == 0;
}

static bool
readFile(void *ctx_arg __unused, const char *path, uint8_t *buf, size_t cap, size_t *out_len)
{
	if (out_len != NULL) {
		*out_len = 0;
	}
	if (path == NULL || buf == NULL || cap == 0) {
		return false;
	}
	char dir_path[128];
	const char *base = NULL;
	if (!splitParentAndBase(path, dir_path, sizeof(dir_path), &base)) {
		return false;
	}
	vfs_context_t ctx = vfs_context_kernel();
	vnode_t dvp = NULLVP;
	if (!lookupVerifiedDir(dir_path, &dvp, ctx)) {
		return false;
	}
	vnode_t vp = NULLVP;
	int err = vnode_open(path, FREAD | O_NONBLOCK, 0, VNODE_LOOKUP_NOFOLLOW_ANY, &vp, ctx);
	size_t actual_len = 0;
	if (err == 0) {
		struct vnode_attr va;
		VATTR_INIT(&va);
		VATTR_WANTED(&va, va_uid);
		VATTR_WANTED(&va, va_mode);
		VATTR_WANTED(&va, va_nlink);
		VATTR_WANTED(&va, va_data_size);
		if (!vnode_isreg(vp) || vnode_mount(vp) != vnode_mount(dvp) ||
		    vnode_getattr(vp, &va, ctx) != 0 ||
		    !VATTR_IS_SUPPORTED(&va, va_uid) || !VATTR_IS_SUPPORTED(&va, va_mode) ||
		    !VATTR_IS_SUPPORTED(&va, va_nlink) || !VATTR_IS_SUPPORTED(&va, va_data_size) ||
		    va.va_uid != 0 || (va.va_mode & 07777) != 0600 ||
		    va.va_nlink != 1 || va.va_data_size == 0 || va.va_data_size > cap) {
			err = EACCES;
		} else {
			int resid = 0;
			err = vn_rdwr(UIO_READ, vp, (caddr_t)buf, (int)va.va_data_size, 0,
			    UIO_SYSSPACE, 0, vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
			if (err == 0 && resid != 0) {
				err = EIO;
			}
			if (err == 0) {
				actual_len = (size_t)va.va_data_size;
			}
		}
		int cerr = vnode_close(vp, FREAD, ctx);
		if (err == 0) {
			err = cerr;
		}
	}
	vnode_put(dvp);
	if (err == 0 && out_len != NULL) {
		*out_len = actual_len;
	}
	return err == 0;
}

static bool
fileExists(void *ctx_arg __unused, const char *path)
{
	if (path == NULL) {
		return false;
	}
	vfs_context_t ctx = vfs_context_kernel();
	vnode_t vp = NULLVP;
	if (vnode_lookup(path, VNODE_LOOKUP_NOFOLLOW_ANY, &vp, ctx) != 0) {
		return false;
	}
	bool reg = vnode_isreg(vp);
	vnode_put(vp);
	return reg;
}

static bool
hwkmGenerate(void *ctx_arg __unused, uint8_t lt_out[100], size_t *len_out)
{
	return annibale_qtee_hwkm_generate(lt_out, len_out) == 0;
}

static bool
hwkmPrepareAndDerive(void *ctx_arg __unused, const uint8_t *lt, size_t lt_len, uint8_t sw_out[32])
{
	return annibale_qtee_hwkm_prepare_and_derive(lt, lt_len, sw_out) == 0;
}

static uint64_t
nowUs(void *ctx_arg __unused)
{
	uint64_t ticks = 0, ns = 0;
	clock_get_uptime(&ticks);
	absolutetime_to_nanoseconds(ticks, &ns);
	return ns / 1000ULL;
}

static bool
bioEnrolled(void *ctx_arg __unused)
{
	uint8_t hash[32];
	annibale_fp_prime_bio_hash();
	bool ok = annibale_fp_current_bio_hash(hash);
	mini_aks_zero(hash, sizeof(hash));
	return ok;
}

static bool
resetBootArg(void *ctx_arg __unused)
{
	uint32_t reset_flag = 0;
	return PE_parse_boot_argn("aks_v2_reset", &reset_flag, sizeof(reset_flag)) && reset_flag == 1u;
}

static bool
renameIfExists(void *ctx_arg, const char *src_path, const char *dst_path)
{
	if (!fileExists(ctx_arg, src_path)) {
		return false;
	}
	return renameDirSync(ctx_arg, src_path, dst_path);
}

static bool
readRefKey(void *ctx_arg __unused, uint8_t out_key[32])
{
	size_t len = 0;
	return readFile(NULL, "/private/var/.mini-aks-ref-v1", out_key, 32u, &len) && len == 32u;
}

} /* namespace MiniAKSV2Plat */

#endif /* _IOKIT_MINIAKSV2STORAGE_H */
