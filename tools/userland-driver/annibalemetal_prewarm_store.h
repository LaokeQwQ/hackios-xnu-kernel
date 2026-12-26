/*
 * Content-addressed pipeline prewarm blob store and compact ANNHARV2 entry codec.
 *
 * Pure C11 header (no Objective-C or Mesa headers) so both annibalemetal_prewarm.inc
 * and host ASan+UBSan tests compile and verify the exact same implementation.
 * Crash quarantine, cache-key lifecycle, and 3-stage LRU pruning live in
 * annibalemetal_prewarm_policy.h.
 */
#ifndef ANNIBALEMETAL_PREWARM_STORE_H
#define ANNIBALEMETAL_PREWARM_STORE_H

#include <CommonCrypto/CommonDigest.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#define RW_PREWARM_DEFAULT_DIR          "/private/var/db/annibale-pipeharvest"
#define RW_PREWARM_V2_MAGIC             "ANNHARV2"
#define RW_PREWARM_SHA_BYTES            32u
#define RW_PREWARM_HEX_LEN              65u
#define RW_PREWARM_PROG_MAX             64u
#define RW_PREWARM_ID_MAX               64u
#define RW_PREWARM_MAX_BLOB             (32u << 20)
#define RW_PREWARM_MAX_ENTRY            (2u << 20)
#define RW_PREWARM_MAX_NODES            1024u
#define RW_PREWARM_MAX_LINKED           16u
#define RW_PREWARM_MAX_ARGS             256u
#define RW_PREWARM_MAX_ENTRIES_PER_PROG 512u
#define RW_PREWARM_V2_FIXED             128u

struct rw_prewarm_node_in {
	const char *function;
	const int *args;
	unsigned num_args;
	const unsigned *after;
	unsigned num_after;
	const void *bitcode;
	size_t size;
};

struct rw_prewarm_linked_in {
	const char *name;
	unsigned output;
	const struct rw_prewarm_node_in *nodes;
	unsigned num_nodes;
};

struct rw_prewarm_node_out {
	char *function;
	int *args;
	unsigned num_args;
	unsigned *after;
	unsigned num_after;
	uint8_t bitcode_sha[RW_PREWARM_SHA_BYTES];
	uint32_t bitcode_size;
	uint8_t *bitcode; /* NULL until rw_prewarm_entry_load_blobs() */
};

struct rw_prewarm_linked_out {
	char *name;
	unsigned output;
	struct rw_prewarm_node_out *nodes;
	unsigned num_nodes;
};

struct rw_prewarm_entry {
	uint8_t key[RW_PREWARM_SHA_BYTES];
	uint8_t vblob_sha[RW_PREWARM_SHA_BYTES];
	uint8_t fblob_sha[RW_PREWARM_SHA_BYTES];
	uint32_t vair_len;
	uint32_t fair_len;
	char *vname;
	char *fname;
	uint8_t *shape;
	uint32_t shape_size;
	unsigned num_linked;
	struct rw_prewarm_linked_out linked[RW_PREWARM_MAX_LINKED];
	uint8_t *vair; /* NULL until rw_prewarm_entry_load_blobs() */
	uint8_t *fair;
	void **allocs;
	unsigned nallocs;
	unsigned alloc_cap;
};

struct rw_prewarm_digest_list {
	uint8_t (*items)[RW_PREWARM_SHA_BYTES];
	size_t count;
	size_t cap;
};

static unsigned rw_prewarm_tmp_seq;

static inline uint32_t
rw_prewarm_u32(const uint8_t *at)
{
	uint32_t v;
	memcpy(&v, at, sizeof(v));
	return v;
}

static inline void
rw_prewarm_put_u32(uint8_t *at, uint32_t v)
{
	memcpy(at, &v, sizeof(v));
}

static inline uint32_t
rw_prewarm_fnv1a(const uint8_t *bytes, size_t length)
{
	uint32_t hash = 2166136261u;
	for (size_t i = 0; i < length; i++) {
		hash = (hash ^ bytes[i]) * 16777619u;
	}
	return hash;
}

static inline void
rw_prewarm_hex_encode(const uint8_t digest[RW_PREWARM_SHA_BYTES], char out[RW_PREWARM_HEX_LEN])
{
	static const char hex[] = "0123456789abcdef";
	for (unsigned i = 0; i < RW_PREWARM_SHA_BYTES; i++) {
		out[2u * i] = hex[digest[i] >> 4];
		out[2u * i + 1u] = hex[digest[i] & 0xfu];
	}
	out[64] = '\0';
}

static inline int
rw_prewarm_hex_nibble(char c)
{
	if (c >= '0' && c <= '9') {
		return c - '0';
	}
	if (c >= 'a' && c <= 'f') {
		return 10 + (c - 'a');
	}
	if (c >= 'A' && c <= 'F') {
		return 10 + (c - 'A');
	}
	return -1;
}

static inline bool
rw_prewarm_hex_decode(const char *hex, uint8_t out[RW_PREWARM_SHA_BYTES])
{
	if (hex == NULL || strlen(hex) != 64u) {
		return false;
	}
	for (unsigned i = 0; i < RW_PREWARM_SHA_BYTES; i++) {
		int hi = rw_prewarm_hex_nibble(hex[2u * i]);
		int lo = rw_prewarm_hex_nibble(hex[2u * i + 1u]);
		if (hi < 0 || lo < 0) {
			return false;
		}
		out[i] = (uint8_t)((hi << 4) | lo);
	}
	return true;
}

static inline void
rw_prewarm_sha256(const void *data, size_t len, uint8_t out[RW_PREWARM_SHA_BYTES])
{
	CC_SHA256_CTX ctx;
	CC_SHA256_Init(&ctx);
	const uint8_t *p = (const uint8_t *)data;
	while (len != 0) {
		CC_LONG chunk = len > (size_t)UINT32_MAX ? UINT32_MAX : (CC_LONG)len;
		CC_SHA256_Update(&ctx, p, chunk);
		p += chunk;
		len -= chunk;
	}
	CC_SHA256_Final(out, &ctx);
}

static inline void
rw_prewarm_sanitize_token(const char *in, char *out, size_t out_size, const char *fallback)
{
	if (out_size == 0) {
		return;
	}
	size_t n = 0;
	if (in != NULL) {
		for (size_t i = 0; in[i] != '\0' && n + 1u < out_size; i++) {
			unsigned char c = (unsigned char)in[i];
			bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
			    (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-';
			out[n++] = ok ? (char)c : '_';
		}
	}
	out[n] = '\0';
	if (n == 0 || strcmp(out, ".") == 0 || strcmp(out, "..") == 0) {
		snprintf(out, out_size, "%s", fallback);
	}
}

static inline void
rw_prewarm_sanitize_prog(const char *prog, char out[RW_PREWARM_PROG_MAX])
{
	rw_prewarm_sanitize_token(prog, out, RW_PREWARM_PROG_MAX, "unknown");
}

static inline bool
rw_prewarm_id_usable(const char *id)
{
	return id != NULL && id[0] != '\0' && strcmp(id, "none") != 0;
}

static inline bool
rw_prewarm_mkdir_777(const char *path)
{
	if (mkdir(path, 0777) == 0) {
		(void)chmod(path, 0777);
		return true;
	}
	return errno == EEXIST;
}

static inline bool
rw_prewarm_ensure_dirs(const char *root, const char *prog_safe)
{
	char sub[PATH_MAX];
	if (!rw_prewarm_mkdir_777(root)) {
		return false;
	}
	if (snprintf(sub, sizeof(sub), "%s/blobs", root) >= (int)sizeof(sub) ||
	    !rw_prewarm_mkdir_777(sub)) {
		return false;
	}
	if (snprintf(sub, sizeof(sub), "%s/entries", root) >= (int)sizeof(sub) ||
	    !rw_prewarm_mkdir_777(sub)) {
		return false;
	}
	if (snprintf(sub, sizeof(sub), "%s/state", root) >= (int)sizeof(sub) ||
	    !rw_prewarm_mkdir_777(sub)) {
		return false;
	}
	if (prog_safe != NULL && prog_safe[0] != '\0') {
		if (snprintf(sub, sizeof(sub), "%s/entries/%s", root, prog_safe) >= (int)sizeof(sub) ||
		    !rw_prewarm_mkdir_777(sub)) {
			return false;
		}
	}
	return true;
}

static inline bool
rw_prewarm_atomic_write(const char *path, const void *data, size_t len, bool do_fsync)
{
	char tmp[PATH_MAX];
	unsigned seq = __atomic_add_fetch(&rw_prewarm_tmp_seq, 1u, __ATOMIC_RELAXED);
	int n = snprintf(tmp, sizeof(tmp), "%s.tmp.%ld.%u", path, (long)getpid(), seq);
	if (n <= 0 || (size_t)n >= sizeof(tmp)) {
		return false;
	}
	int fd = open(tmp, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0666);
	if (fd < 0) {
		return false;
	}
	(void)fchmod(fd, 0666);
	const uint8_t *p = (const uint8_t *)data;
	size_t off = 0;
	bool ok = true;
	while (off < len) {
		ssize_t w = write(fd, p + off, len - off);
		if (w < 0) {
			if (errno == EINTR) {
				continue;
			}
			ok = false;
			break;
		}
		if (w == 0) {
			ok = false;
			break;
		}
		off += (size_t)w;
	}
	if (ok && do_fsync && fsync(fd) != 0) {
		ok = false;
	}
	if (close(fd) != 0) {
		ok = false;
	}
	if (!ok || rename(tmp, path) != 0) {
		(void)unlink(tmp);
		return false;
	}
	return true;
}

static inline bool
rw_prewarm_read_file(const char *path, size_t max_bytes, uint8_t **out_buf, size_t *out_len)
{
	*out_buf = NULL;
	*out_len = 0;
	int fd = open(path, O_RDONLY | O_CLOEXEC);
	if (fd < 0) {
		return false;
	}
	struct stat st;
	if (fstat(fd, &st) != 0 || !S_ISREG(st.st_mode) || st.st_size < 0 ||
	    (uint64_t)st.st_size > max_bytes) {
		close(fd);
		return false;
	}
	size_t sz = (size_t)st.st_size;
	uint8_t *buf = (uint8_t *)malloc(sz != 0 ? sz + 1u : 1u);
	if (buf == NULL) {
		close(fd);
		return false;
	}
	size_t off = 0;
	while (off < sz) {
		ssize_t r = read(fd, buf + off, sz - off);
		if (r < 0) {
			if (errno == EINTR) {
				continue;
			}
			free(buf);
			close(fd);
			return false;
		}
		if (r == 0) {
			free(buf);
			close(fd);
			return false;
		}
		off += (size_t)r;
	}
	close(fd);
	buf[sz] = '\0';
	*out_buf = buf;
	*out_len = sz;
	return true;
}

/* ---- Digest list helpers ---- */

static inline void
rw_prewarm_dlist_free(struct rw_prewarm_digest_list *l)
{
	free(l->items);
	l->items = NULL;
	l->count = 0;
	l->cap = 0;
}

static inline bool
rw_prewarm_dlist_has(const struct rw_prewarm_digest_list *l, const uint8_t d[RW_PREWARM_SHA_BYTES])
{
	for (size_t i = 0; i < l->count; i++) {
		if (memcmp(l->items[i], d, RW_PREWARM_SHA_BYTES) == 0) {
			return true;
		}
	}
	return false;
}

static inline bool
rw_prewarm_dlist_add_unique(struct rw_prewarm_digest_list *l, const uint8_t d[RW_PREWARM_SHA_BYTES])
{
	if (rw_prewarm_dlist_has(l, d)) {
		return true;
	}
	if (l->count == l->cap) {
		size_t ncap = l->cap != 0 ? l->cap * 2u : 16u;
		uint8_t (*grown)[RW_PREWARM_SHA_BYTES] =
		    (uint8_t (*)[RW_PREWARM_SHA_BYTES])realloc(l->items, ncap * RW_PREWARM_SHA_BYTES);
		if (grown == NULL) {
			return false;
		}
		l->items = grown;
		l->cap = ncap;
	}
	memcpy(l->items[l->count++], d, RW_PREWARM_SHA_BYTES);
	return true;
}

static inline void
rw_prewarm_dlist_remove(struct rw_prewarm_digest_list *l, const uint8_t d[RW_PREWARM_SHA_BYTES])
{
	for (size_t i = 0; i < l->count; i++) {
		if (memcmp(l->items[i], d, RW_PREWARM_SHA_BYTES) == 0) {
			if (i + 1u < l->count) {
				memmove(l->items[i], l->items[i + 1u],
				    (l->count - i - 1u) * RW_PREWARM_SHA_BYTES);
			}
			l->count--;
			return;
		}
	}
}

/* ---- Entry memory helpers ---- */

static inline bool
rw_prewarm_entry_track(struct rw_prewarm_entry *e, void *p)
{
	if (e->nallocs == e->alloc_cap) {
		unsigned cap = e->alloc_cap != 0 ? 2u * e->alloc_cap : 16u;
		void **grown = (void **)realloc(e->allocs, cap * sizeof(*grown));
		if (grown == NULL) {
			return false;
		}
		e->allocs = grown;
		e->alloc_cap = cap;
	}
	e->allocs[e->nallocs++] = p;
	return true;
}

static inline void *
rw_prewarm_entry_alloc(struct rw_prewarm_entry *e, size_t size)
{
	void *p = malloc(size != 0 ? size : 1u);
	if (p == NULL) {
		return NULL;
	}
	if (!rw_prewarm_entry_track(e, p)) {
		free(p);
		return NULL;
	}
	return p;
}

static inline void
rw_prewarm_entry_free(struct rw_prewarm_entry *e)
{
	for (unsigned i = 0; i < e->nallocs; i++) {
		free(e->allocs[i]);
	}
	free(e->allocs);
	memset(e, 0, sizeof(*e));
}

static inline char *
rw_prewarm_entry_strdup(struct rw_prewarm_entry *e, const uint8_t *bytes, uint32_t len)
{
	if (len == 0) {
		return NULL;
	}
	char *s = (char *)rw_prewarm_entry_alloc(e, (size_t)len + 1u);
	if (s != NULL) {
		memcpy(s, bytes, len);
		s[len] = '\0';
	}
	return s;
}

/* ---- Content-addressed blob store ---- */

static inline bool
rw_prewarm_blob_put(const char *root, const void *data, size_t len,
    uint8_t sha_out[RW_PREWARM_SHA_BYTES])
{
	if (data == NULL || len == 0 || len > RW_PREWARM_MAX_BLOB) {
		memset(sha_out, 0, RW_PREWARM_SHA_BYTES);
		return len == 0;
	}
	rw_prewarm_sha256(data, len, sha_out);
	char hex[RW_PREWARM_HEX_LEN];
	char path[PATH_MAX];
	rw_prewarm_hex_encode(sha_out, hex);
	if (snprintf(path, sizeof(path), "%s/blobs/%s", root, hex) >= (int)sizeof(path)) {
		return false;
	}
	struct stat st;
	if (stat(path, &st) == 0 && S_ISREG(st.st_mode) && (uint64_t)st.st_size == (uint64_t)len) {
		/* Refresh mtime so a concurrent pruner does not treat this blob as an old orphan. */
		(void)utimes(path, NULL);
		return true;
	}
	return rw_prewarm_atomic_write(path, data, len, false);
}

static inline uint8_t *
rw_prewarm_blob_get(const char *root, const uint8_t sha[RW_PREWARM_SHA_BYTES], uint32_t expected_len)
{
	if (expected_len == 0 || expected_len > RW_PREWARM_MAX_BLOB) {
		return NULL;
	}
	char hex[RW_PREWARM_HEX_LEN];
	char path[PATH_MAX];
	rw_prewarm_hex_encode(sha, hex);
	if (snprintf(path, sizeof(path), "%s/blobs/%s", root, hex) >= (int)sizeof(path)) {
		return NULL;
	}
	uint8_t *buf = NULL;
	size_t len = 0;
	if (!rw_prewarm_read_file(path, expected_len, &buf, &len)) {
		return NULL;
	}
	if (len != expected_len) {
		free(buf);
		return NULL;
	}
	uint8_t actual[RW_PREWARM_SHA_BYTES];
	rw_prewarm_sha256(buf, len, actual);
	if (memcmp(actual, sha, RW_PREWARM_SHA_BYTES) != 0) {
		free(buf);
		return NULL;
	}
	return buf;
}

/* ---- Compact ANNHARV2 entry serialization & parsing ---- */

static inline bool
rw_prewarm_entry_parse_meta(const uint8_t *buf, size_t len, uint32_t expected_shape_size,
    struct rw_prewarm_entry *e)
{
	memset(e, 0, sizeof(*e));
	if (buf == NULL || len < RW_PREWARM_V2_FIXED + 4u || len > RW_PREWARM_MAX_ENTRY) {
		return false;
	}
	if (memcmp(buf, RW_PREWARM_V2_MAGIC, 8u) != 0) {
		return false;
	}
	if (rw_prewarm_fnv1a(buf, len - 4u) != rw_prewarm_u32(buf + len - 4u)) {
		return false;
	}
	uint32_t shape_size = rw_prewarm_u32(buf + 8u);
	if (shape_size == 0 || shape_size > 65536u ||
	    (expected_shape_size != 0 && shape_size != expected_shape_size)) {
		return false;
	}
	memcpy(e->key, buf + 12u, RW_PREWARM_SHA_BYTES);
	memcpy(e->vblob_sha, buf + 44u, RW_PREWARM_SHA_BYTES);
	memcpy(e->fblob_sha, buf + 76u, RW_PREWARM_SHA_BYTES);
	e->vair_len = rw_prewarm_u32(buf + 108u);
	uint32_t vname_len = rw_prewarm_u32(buf + 112u);
	e->fair_len = rw_prewarm_u32(buf + 116u);
	uint32_t fname_len = rw_prewarm_u32(buf + 120u);
	uint32_t num_linked = rw_prewarm_u32(buf + 124u);

	if (e->vair_len > RW_PREWARM_MAX_BLOB || e->fair_len > RW_PREWARM_MAX_BLOB ||
	    num_linked > RW_PREWARM_MAX_LINKED) {
		return false;
	}
	const uint8_t *p = buf + RW_PREWARM_V2_FIXED;
	const uint8_t *stop = buf + len - 4u;

#define RW_P2_TAKE(dst, nbytes) \
	do { \
		if ((size_t)(nbytes) > (size_t)(stop - p)) { goto corrupt; } \
		(dst) = p; \
		p += (size_t)(nbytes); \
	} while (0)

	const uint8_t *vname, *fname, *shape_ptr;
	RW_P2_TAKE(vname, vname_len);
	RW_P2_TAKE(fname, fname_len);
	RW_P2_TAKE(shape_ptr, shape_size);

	e->vname = rw_prewarm_entry_strdup(e, vname, vname_len);
	e->fname = rw_prewarm_entry_strdup(e, fname, fname_len);
	if ((vname_len != 0 && e->vname == NULL) || (fname_len != 0 && e->fname == NULL)) {
		goto corrupt;
	}
	e->shape = (uint8_t *)rw_prewarm_entry_alloc(e, shape_size);
	if (e->shape == NULL) {
		goto corrupt;
	}
	memcpy(e->shape, shape_ptr, shape_size);
	e->shape_size = shape_size;
	e->num_linked = num_linked;

	for (unsigned i = 0; i < num_linked; i++) {
		const uint8_t *hdr;
		RW_P2_TAKE(hdr, 12u);
		uint32_t name_len = rw_prewarm_u32(hdr);
		uint32_t output = rw_prewarm_u32(hdr + 4u);
		uint32_t num_nodes = rw_prewarm_u32(hdr + 8u);
		if (num_nodes == 0 || num_nodes > RW_PREWARM_MAX_NODES) {
			goto corrupt;
		}
		const uint8_t *lname;
		RW_P2_TAKE(lname, name_len);
		struct rw_prewarm_linked_out *lf = &e->linked[i];
		lf->name = rw_prewarm_entry_strdup(e, lname, name_len);
		if (name_len != 0 && lf->name == NULL) {
			goto corrupt;
		}
		lf->output = output;
		lf->num_nodes = num_nodes;
		lf->nodes = (struct rw_prewarm_node_out *)rw_prewarm_entry_alloc(
		    e, (size_t)num_nodes * sizeof(*lf->nodes));
		if (lf->nodes == NULL) {
			goto corrupt;
		}
		memset(lf->nodes, 0, (size_t)num_nodes * sizeof(*lf->nodes));
		for (unsigned j = 0; j < num_nodes; j++) {
			const uint8_t *nhdr;
			RW_P2_TAKE(nhdr, 16u + RW_PREWARM_SHA_BYTES);
			uint32_t fn_len = rw_prewarm_u32(nhdr);
			uint32_t nargs = rw_prewarm_u32(nhdr + 4u);
			uint32_t nafter = rw_prewarm_u32(nhdr + 8u);
			uint32_t bc_len = rw_prewarm_u32(nhdr + 12u);
			if (bc_len > RW_PREWARM_MAX_BLOB || nargs > RW_PREWARM_MAX_ARGS ||
			    nafter > RW_PREWARM_MAX_ARGS) {
				goto corrupt;
			}
			struct rw_prewarm_node_out *nd = &lf->nodes[j];
			memcpy(nd->bitcode_sha, nhdr + 16u, RW_PREWARM_SHA_BYTES);
			nd->bitcode_size = bc_len;
			const uint8_t *fn_bytes, *args_bytes, *after_bytes;
			RW_P2_TAKE(fn_bytes, fn_len);
			RW_P2_TAKE(args_bytes, 4u * nargs);
			RW_P2_TAKE(after_bytes, 4u * nafter);
			nd->function = rw_prewarm_entry_strdup(e, fn_bytes, fn_len);
			if (fn_len != 0 && nd->function == NULL) {
				goto corrupt;
			}
			nd->num_args = nargs;
			nd->num_after = nafter;
			if (nargs != 0) {
				nd->args = (int *)rw_prewarm_entry_alloc(e, 4u * (size_t)nargs);
				if (nd->args == NULL) {
					goto corrupt;
				}
				memcpy(nd->args, args_bytes, 4u * (size_t)nargs);
			}
			if (nafter != 0) {
				nd->after = (unsigned *)rw_prewarm_entry_alloc(e, 4u * (size_t)nafter);
				if (nd->after == NULL) {
					goto corrupt;
				}
				memcpy(nd->after, after_bytes, 4u * (size_t)nafter);
			}
		}
	}
	if (p != stop) {
		goto corrupt;
	}
#undef RW_P2_TAKE
	return true;
corrupt:
	rw_prewarm_entry_free(e);
	return false;
}

static inline bool
rw_prewarm_entry_collect_blobs(const struct rw_prewarm_entry *e,
    struct rw_prewarm_digest_list *out)
{
	if (e->vair_len != 0 && !rw_prewarm_dlist_add_unique(out, e->vblob_sha)) {
		return false;
	}
	if (e->fair_len != 0 && !rw_prewarm_dlist_add_unique(out, e->fblob_sha)) {
		return false;
	}
	for (unsigned i = 0; i < e->num_linked; i++) {
		for (unsigned j = 0; j < e->linked[i].num_nodes; j++) {
			const struct rw_prewarm_node_out *nd = &e->linked[i].nodes[j];
			if (nd->bitcode_size != 0 &&
			    !rw_prewarm_dlist_add_unique(out, nd->bitcode_sha)) {
				return false;
			}
		}
	}
	return true;
}

static inline bool
rw_prewarm_entry_load_blobs(const char *root, struct rw_prewarm_entry *e)
{
	if (e->vair_len != 0) {
		uint8_t *b = rw_prewarm_blob_get(root, e->vblob_sha, e->vair_len);
		if (b == NULL || !rw_prewarm_entry_track(e, b)) {
			free(b);
			return false;
		}
		e->vair = b;
	}
	if (e->fair_len != 0) {
		if (e->vair != NULL && e->fair_len == e->vair_len &&
		    memcmp(e->fblob_sha, e->vblob_sha, RW_PREWARM_SHA_BYTES) == 0) {
			e->fair = e->vair;
		} else {
			uint8_t *b = rw_prewarm_blob_get(root, e->fblob_sha, e->fair_len);
			if (b == NULL || !rw_prewarm_entry_track(e, b)) {
				free(b);
				return false;
			}
			e->fair = b;
		}
	}
	for (unsigned i = 0; i < e->num_linked; i++) {
		for (unsigned j = 0; j < e->linked[i].num_nodes; j++) {
			struct rw_prewarm_node_out *nd = &e->linked[i].nodes[j];
			if (nd->bitcode_size == 0) {
				nd->bitcode = NULL;
				continue;
			}
			uint8_t *b = rw_prewarm_blob_get(root, nd->bitcode_sha, nd->bitcode_size);
			if (b == NULL || !rw_prewarm_entry_track(e, b)) {
				free(b);
				return false;
			}
			nd->bitcode = b;
		}
	}
	return true;
}

static inline bool
rw_prewarm_entry_write(const char *root, const char *prog,
    const uint8_t key[RW_PREWARM_SHA_BYTES],
    const void *vair, size_t vair_len, const char *vname,
    const void *fair, size_t fair_len, const char *fname,
    const void *shape, uint32_t shape_size,
    const struct rw_prewarm_linked_in *linked, unsigned num_linked)
{
	if (root == NULL || shape == NULL || shape_size == 0 ||
	    num_linked > RW_PREWARM_MAX_LINKED ||
	    vair_len > RW_PREWARM_MAX_BLOB || fair_len > RW_PREWARM_MAX_BLOB) {
		return false;
	}
	char prog_safe[RW_PREWARM_PROG_MAX];
	rw_prewarm_sanitize_prog(prog, prog_safe);
	if (!rw_prewarm_ensure_dirs(root, prog_safe)) {
		return false;
	}

	uint8_t vsha[RW_PREWARM_SHA_BYTES] = { 0 };
	uint8_t fsha[RW_PREWARM_SHA_BYTES] = { 0 };
	if (vair_len != 0 && !rw_prewarm_blob_put(root, vair, vair_len, vsha)) {
		return false;
	}
	if (fair_len != 0 && !rw_prewarm_blob_put(root, fair, fair_len, fsha)) {
		return false;
	}

	uint32_t vname_len = vname != NULL ? (uint32_t)strlen(vname) : 0u;
	uint32_t fname_len = fname != NULL ? (uint32_t)strlen(fname) : 0u;
	uint64_t total = (uint64_t)RW_PREWARM_V2_FIXED + vname_len + fname_len + shape_size + 4u;
	for (unsigned i = 0; i < num_linked; i++) {
		if (linked[i].num_nodes == 0 || linked[i].num_nodes > RW_PREWARM_MAX_NODES) {
			return false;
		}
		total += 12u + (linked[i].name != NULL ? strlen(linked[i].name) : 0u);
		for (unsigned j = 0; j < linked[i].num_nodes; j++) {
			const struct rw_prewarm_node_in *nd = &linked[i].nodes[j];
			if (nd->size > RW_PREWARM_MAX_BLOB || nd->num_args > RW_PREWARM_MAX_ARGS ||
			    nd->num_after > RW_PREWARM_MAX_ARGS) {
				return false;
			}
			total += 16u + RW_PREWARM_SHA_BYTES +
			    (nd->function != NULL ? strlen(nd->function) : 0u) +
			    4u * (uint64_t)nd->num_args + 4u * (uint64_t)nd->num_after;
		}
	}
	if (total > RW_PREWARM_MAX_ENTRY) {
		return false;
	}

	uint8_t *rec = (uint8_t *)malloc((size_t)total);
	if (rec == NULL) {
		return false;
	}
	uint8_t *p = rec;
	memcpy(p, RW_PREWARM_V2_MAGIC, 8u);
	rw_prewarm_put_u32(p + 8u, shape_size);
	memcpy(p + 12u, key, RW_PREWARM_SHA_BYTES);
	memcpy(p + 44u, vsha, RW_PREWARM_SHA_BYTES);
	memcpy(p + 76u, fsha, RW_PREWARM_SHA_BYTES);
	rw_prewarm_put_u32(p + 108u, (uint32_t)vair_len);
	rw_prewarm_put_u32(p + 112u, vname_len);
	rw_prewarm_put_u32(p + 116u, (uint32_t)fair_len);
	rw_prewarm_put_u32(p + 120u, fname_len);
	rw_prewarm_put_u32(p + 124u, num_linked);
	p += RW_PREWARM_V2_FIXED;

	if (vname_len != 0) {
		memcpy(p, vname, vname_len);
		p += vname_len;
	}
	if (fname_len != 0) {
		memcpy(p, fname, fname_len);
		p += fname_len;
	}
	memcpy(p, shape, shape_size);
	p += shape_size;

	for (unsigned i = 0; i < num_linked; i++) {
		uint32_t name_len = linked[i].name != NULL ? (uint32_t)strlen(linked[i].name) : 0u;
		rw_prewarm_put_u32(p, name_len);
		rw_prewarm_put_u32(p + 4u, linked[i].output);
		rw_prewarm_put_u32(p + 8u, linked[i].num_nodes);
		p += 12u;
		if (name_len != 0) {
			memcpy(p, linked[i].name, name_len);
			p += name_len;
		}
		for (unsigned j = 0; j < linked[i].num_nodes; j++) {
			const struct rw_prewarm_node_in *nd = &linked[i].nodes[j];
			uint8_t nsha[RW_PREWARM_SHA_BYTES] = { 0 };
			if (nd->size != 0 && nd->bitcode != NULL) {
				if (!rw_prewarm_blob_put(root, nd->bitcode, nd->size, nsha)) {
					free(rec);
					return false;
				}
			}
			uint32_t fn_len = nd->function != NULL ? (uint32_t)strlen(nd->function) : 0u;
			uint32_t bc_len = (nd->bitcode != NULL && nd->size != 0) ? (uint32_t)nd->size : 0u;
			rw_prewarm_put_u32(p, fn_len);
			rw_prewarm_put_u32(p + 4u, nd->num_args);
			rw_prewarm_put_u32(p + 8u, nd->num_after);
			rw_prewarm_put_u32(p + 12u, bc_len);
			memcpy(p + 16u, nsha, RW_PREWARM_SHA_BYTES);
			p += 16u + RW_PREWARM_SHA_BYTES;
			if (fn_len != 0) {
				memcpy(p, nd->function, fn_len);
				p += fn_len;
			}
			if (nd->num_args != 0 && nd->args != NULL) {
				memcpy(p, nd->args, 4u * (size_t)nd->num_args);
				p += 4u * (size_t)nd->num_args;
			}
			if (nd->num_after != 0 && nd->after != NULL) {
				memcpy(p, nd->after, 4u * (size_t)nd->num_after);
				p += 4u * (size_t)nd->num_after;
			}
		}
	}
	if ((size_t)(p - rec) != (size_t)total - 4u) {
		free(rec);
		return false;
	}
	rw_prewarm_put_u32(p, rw_prewarm_fnv1a(rec, (size_t)total - 4u));

	char key_hex[RW_PREWARM_HEX_LEN];
	char entry_path[PATH_MAX];
	rw_prewarm_hex_encode(key, key_hex);
	if (snprintf(entry_path, sizeof(entry_path), "%s/entries/%s/%s", root, prog_safe, key_hex) >=
	    (int)sizeof(entry_path)) {
		free(rec);
		return false;
	}
	bool ok = rw_prewarm_atomic_write(entry_path, rec, (size_t)total, false);
	free(rec);
	return ok;
}

static inline void
rw_prewarm_touch_entry(const char *root, const char *prog, const uint8_t key[RW_PREWARM_SHA_BYTES])
{
	char prog_safe[RW_PREWARM_PROG_MAX];
	char key_hex[RW_PREWARM_HEX_LEN];
	char path[PATH_MAX];
	rw_prewarm_sanitize_prog(prog, prog_safe);
	rw_prewarm_hex_encode(key, key_hex);
	if (snprintf(path, sizeof(path), "%s/entries/%s/%s", root, prog_safe, key_hex) <
	    (int)sizeof(path)) {
		(void)utimes(path, NULL);
	}
}

#endif /* ANNIBALEMETAL_PREWARM_STORE_H */
