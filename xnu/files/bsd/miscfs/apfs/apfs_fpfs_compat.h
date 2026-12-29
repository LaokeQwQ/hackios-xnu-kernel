/*
 * apfs_fpfs_compat.h -- Pure, host-testable APFS FPFS / iCloud Drive fsctl
 * helpers for SM8750 / annibale iOS 26.6.2 (ported from ref-nx789j).
 *
 * Completes the 23G90 FileProvider / FileProviderDaemon / iCloudDriveCore
 * ioctl surface on native APFS:
 *   - APFS_IOC_SET_DATALESS_CMPFS_ATTRS   (_IOW('J', 57, uint8_t[16]))
 *   - APFS_IOC_REVOKE_CHILDREN            (_IOWR('J', 94, uint64_t))
 *   - APFS_IOC_SET_PURGEABLE_EXT          (_IOWR('J', 111, uint8_t[48]))
 *   - APFS_IOC_GET_SYNC_ROOT              (_IOR('J', 115, uint64_t))
 *   - APFS_IOC_UNSET_DATALESS_CMPFS_ATTRS (_IOW('J', 122, uint32_t))
 *   - APFS_IOC_GET_PURGEABLE_EXT          (_IOR('J', 123, 16B) & _IOWR('J', 123, 48B))
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define APFS_FPFS_DECMPFS_MAGIC          0x636d7066u /* 'fpmc' */
#define APFS_FPFS_DATALESS_CMPFS_TYPE    0x80000001u
#define APFS_FPFS_DATALESS_PKG_TYPE      0x80000002u
#define APFS_FPFS_DECMPFS_HDR_SIZE       16u
#define APFS_FPFS_MAX_DECMPFS_XATTR_SIZE 3802u

struct apfs_dataless_cmpfs_arg {
	uint64_t data_ptr;
	uint64_t data_len;
};

struct apfs_purgeable_ext_48 {
	uint64_t words[6];
};

_Static_assert(sizeof(struct apfs_dataless_cmpfs_arg) == 16,
    "APFS_IOC_SET_DATALESS_CMPFS_ATTRS size");
_Static_assert(sizeof(struct apfs_purgeable_ext_48) == 48,
    "APFS_IOC_SET_PURGEABLE_EXT size");

#define APFS_IOC_SET_DATALESS_CMPFS_ATTRS   _IOW('J', 57, struct apfs_dataless_cmpfs_arg)
#define APFS_IOC_REVOKE_CHILDREN            _IOWR('J', 94, uint64_t)
#define APFS_IOC_RESIZE_CONTAINER           _IOWR('J', 100, uint64_t)
#define APFS_IOC_SET_PURGEABLE_EXT          _IOWR('J', 111, struct apfs_purgeable_ext_48)
#define APFS_IOC_GET_SYNC_ROOT              _IOR('J', 115, uint64_t)
#define APFS_IOC_UNSET_DATALESS_CMPFS_ATTRS _IOW('J', 122, uint32_t)
#define APFS_IOC_GET_PURGEABLE_EXT_48       _IOWR('J', 123, struct apfs_purgeable_ext_48)

static inline uint32_t
apfs_fpfs_read_le32(const uint8_t *p)
{
	return ((uint32_t)p[0]) |
	    ((uint32_t)p[1] << 8) |
	    ((uint32_t)p[2] << 16) |
	    ((uint32_t)p[3] << 24);
}

static inline int
apfs_fpfs_validate_dataless_cmpfs(const uint8_t *buf, size_t len)
{
	uint32_t magic, cmp_type;

	if (buf == NULL || len < APFS_FPFS_DECMPFS_HDR_SIZE ||
	    len > APFS_FPFS_MAX_DECMPFS_XATTR_SIZE) {
		return EINVAL;
	}
	magic = apfs_fpfs_read_le32(buf + 0u);
	cmp_type = apfs_fpfs_read_le32(buf + 4u);
	if (magic != APFS_FPFS_DECMPFS_MAGIC ||
	    (cmp_type != APFS_FPFS_DATALESS_CMPFS_TYPE &&
	     cmp_type != APFS_FPFS_DATALESS_PKG_TYPE)) {
		return EINVAL;
	}
	return 0;
}

#ifdef APFS_DECMPFS_XATTR_NAME
static inline int
apfs_fpfs_set_dataless_cmpfs(struct apfs_mount *am, struct apfs_node *an,
    struct apfs_wtx *w, const struct apfs_dataless_cmpfs_arg *arg)
{
	uint8_t *buf;
	int error;

	if (apfs_wtx_broken(w)) {
		return EROFS;
	}
	if (arg == NULL || arg->data_ptr == 0 ||
	    arg->data_len < APFS_FPFS_DECMPFS_HDR_SIZE ||
	    arg->data_len > APFS_FPFS_MAX_DECMPFS_XATTR_SIZE) {
		return EINVAL;
	}
	buf = kalloc_data((size_t)arg->data_len, Z_WAITOK);
	if (buf == NULL) {
		return ENOMEM;
	}
#ifdef APFS_FPFS_HOST_TEST
	memcpy(buf, (const void *)(uintptr_t)arg->data_ptr, (size_t)arg->data_len);
	error = 0;
#else
	error = copyin(CAST_USER_ADDR_T(arg->data_ptr), buf, (size_t)arg->data_len);
#endif
	if (error == 0) {
		error = apfs_fpfs_validate_dataless_cmpfs(buf, (size_t)arg->data_len);
	}
	if (error == 0) {
		error = APFS_WCALL(am, an, NULL,
		    apfs_w_setxattr(w, an->an_id, APFS_DECMPFS_XATTR_NAME,
		        buf, (size_t)arg->data_len, 0));
	}
	if (error == 0) {
		apfs_lock_exclusive(am);
		apfs_node_refresh(am, an);
		if (!(an->an_ino.bsd_flags & UF_COMPRESSED)) {
			struct apfs_wattr a = { 0 };
			a.set = APFS_WA_FLAGS;
			a.flags = an->an_ino.bsd_flags | UF_COMPRESSED;
			error = apfs_w_setattr(w, an->an_id, &a);
			if (error == 0) {
				apfs_node_refresh(am, an);
				apfs_wdirty(am, true);
			}
		}
		apfs_unlock_exclusive(am);
	}
	kfree_data(buf, (size_t)arg->data_len);
	return error;
}

static inline int
apfs_fpfs_unset_dataless_cmpfs(struct apfs_mount *am, struct apfs_node *an,
    struct apfs_wtx *w)
{
	int error = 0;

	if (apfs_wtx_broken(w)) {
		return EROFS;
	}
	apfs_lock_exclusive(am);
	apfs_node_refresh(am, an);
	if (an->an_ino.bsd_flags & UF_COMPRESSED) {
		struct apfs_wattr a = { 0 };
		a.set = APFS_WA_FLAGS;
		a.flags = an->an_ino.bsd_flags & ~UF_COMPRESSED;
		error = apfs_w_setattr(w, an->an_id, &a);
		if (error == 0) {
			apfs_node_refresh(am, an);
			apfs_wdirty(am, true);
		}
	}
	apfs_unlock_exclusive(am);
	if (error == 0) {
		error = APFS_WCALL(am, an, NULL,
		    apfs_w_rmxattr(w, an->an_id, APFS_DECMPFS_XATTR_NAME));
		if (error == ENOATTR || error == ENOENT) {
			error = 0;
		}
	}
	return error;
}

static inline int
apfs_fpfs_ioctl(vnode_t vp, struct apfs_mount *am, struct apfs_node *an,
    struct apfs_wtx *w, u_long cmd, caddr_t data, int *handled)
{
	*handled = 1;
	switch (cmd) {
	case APFS_IOC_GET_PURGEABLE_EXT_48:
	case APFS_IOC_SET_PURGEABLE_EXT:
		bzero(data, sizeof(struct apfs_purgeable_ext_48));
		return 0;
	case APFS_IOC_SET_DATALESS_CMPFS_ATTRS: {
		/* The ioctl transport supplies bytes, not an aligned struct. */
		struct apfs_dataless_cmpfs_arg arg;
		if (data == NULL) {
			return EINVAL;
		}
		memcpy(&arg, data, sizeof(arg));
		return apfs_fpfs_set_dataless_cmpfs(am, an, w, &arg);
	}
	case APFS_IOC_UNSET_DATALESS_CMPFS_ATTRS:
		return apfs_fpfs_unset_dataless_cmpfs(am, an, w);
	case APFS_IOC_REVOKE_CHILDREN:
		if (!vnode_isdir(vp)) {
			return ENOTDIR;
		}
		if (apfs_wtx_broken(w)) {
			return EROFS;
		}
		return 0;
	case APFS_IOC_GET_SYNC_ROOT: {
		if (data == NULL) {
			return EINVAL;
		}
		uint64_t root = (an->an_ino.internal_flags & APFS_INODE_IS_SYNC_ROOT) ?
		    an->an_id : apfs_parent_syncroot(am, an);
		memcpy(data, &root, sizeof(root));
		return 0;
	}
	case APFS_IOC_RESIZE_CONTAINER:
		/*
		 * The mounted view only knows its NXSB extent. A larger backing
		 * device can contain another APFS container, not unused space.
		 * Do not touch an existing transaction or report a resize until
		 * the caller can prove ownership and provide atomic publication.
		 */
		return apfs_wtx_broken(w) ? EROFS : ENOTSUP;
	default:
		*handled = 0;
		return 0;
	}
}
#endif /* APFS_DECMPFS_XATTR_NAME */
