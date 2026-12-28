/*
 * Pipeline prewarm crash isolation, cache-key lifecycle, replay listing, and
 * 3-stage bounded LRU storage pruner.
 *
 * Pure C11 header layered over annibalemetal_prewarm_store.h.
 */
#ifndef ANNIBALEMETAL_PREWARM_POLICY_H
#define ANNIBALEMETAL_PREWARM_POLICY_H

#include "annibalemetal_prewarm_store.h"

#define RW_PREWARM_HIGH_WATER_DEFAULT   (128ULL << 20)
#define RW_PREWARM_LOW_WATER_DEFAULT    (96ULL << 20)
#define RW_PREWARM_ORPHAN_OLD_DEFAULT   (7ULL * 24ULL * 3600ULL)
#define RW_PREWARM_RECENT_GRACE_DEFAULT (10ULL * 60ULL)
#define RW_PREWARM_RECENT_CAP_DEFAULT   (16ULL << 20)

struct rw_prewarm_limits {
	uint64_t high_water_bytes;
	uint64_t low_water_bytes;
	uint64_t orphan_old_sec;
	uint64_t recent_grace_sec;
	uint64_t recent_grace_bytes;
	uint64_t now_sec; /* 0 -> time(NULL) */
};

struct rw_prewarm_quarantine {
	char air_id[RW_PREWARM_ID_MAX];
	struct rw_prewarm_digest_list entries;
	struct rw_prewarm_digest_list suspects;
	struct rw_prewarm_digest_list libraries;
};

enum rw_prewarm_recover_status {
	RW_RECOVER_FAILED = -1,
	RW_RECOVER_CLEAN = 0,
	RW_RECOVER_QUARANTINED = 1,
};

struct rw_prewarm_prune_stats {
	uint64_t bytes_before;
	uint64_t bytes_after;
	uint32_t stage1_orphans;
	uint32_t stage2_orphans;
	uint32_t stage3_entries;
	uint32_t stage3_blobs;
};

struct rw_prewarm_dir_entry {
	char key_hex[RW_PREWARM_HEX_LEN];
	time_t mtime;
};

static inline struct rw_prewarm_limits
rw_prewarm_default_limits(void)
{
	struct rw_prewarm_limits lim = {
		.high_water_bytes = RW_PREWARM_HIGH_WATER_DEFAULT,
		.low_water_bytes = RW_PREWARM_LOW_WATER_DEFAULT,
		.orphan_old_sec = RW_PREWARM_ORPHAN_OLD_DEFAULT,
		.recent_grace_sec = RW_PREWARM_RECENT_GRACE_DEFAULT,
		.recent_grace_bytes = RW_PREWARM_RECENT_CAP_DEFAULT,
		.now_sec = 0,
	};
	return lim;
}

/* ---- Narrowed GPU cache-key, progress, and stop ---- */

static inline bool
rw_prewarm_sync_cache_key(const char *root, const char *air_id, const char *drv_id)
{
	char air_safe[RW_PREWARM_ID_MAX], drv_safe[RW_PREWARM_ID_MAX];
	char want[256], path[PATH_MAX];
	rw_prewarm_sanitize_token(air_id, air_safe, sizeof(air_safe), "none");
	rw_prewarm_sanitize_token(drv_id, drv_safe, sizeof(drv_safe), "none");
	int wlen = snprintf(want, sizeof(want), "air=%s\ndrv=%s\n", air_safe, drv_safe);
	if (wlen <= 0 || (size_t)wlen >= sizeof(want)) {
		return false;
	}
	if (!rw_prewarm_ensure_dirs(root, NULL) ||
	    snprintf(path, sizeof(path), "%s/cache-key", root) >= (int)sizeof(path)) {
		return false;
	}
	uint8_t *existing = NULL;
	size_t elen = 0;
	if (rw_prewarm_read_file(path, 1024u, &existing, &elen)) {
		bool same = (elen == (size_t)wlen && memcmp(existing, want, elen) == 0);
		free(existing);
		if (same) {
			return true;
		}
	}
	return rw_prewarm_atomic_write(path, want, (size_t)wlen, false);
}

static inline void
rw_prewarm_write_progress(const char *root, const char *prog, const char *state,
    unsigned done, unsigned total, unsigned skipped, unsigned quarantined)
{
	char prog_safe[RW_PREWARM_PROG_MAX];
	char path[PATH_MAX], line[160];
	rw_prewarm_sanitize_prog(prog, prog_safe);
	int n = snprintf(line, sizeof(line), "%s %u %u %u %u\n",
	    state != NULL ? state : "idle", done, total, skipped, quarantined);
	if (n <= 0 || (size_t)n >= sizeof(line)) {
		return;
	}
	if (snprintf(path, sizeof(path), "%s/progress.%s", root, prog_safe) < (int)sizeof(path)) {
		(void)rw_prewarm_atomic_write(path, line, (size_t)n, false);
	}
}

static inline bool
rw_prewarm_stop_file_present(const char *root)
{
	char path[PATH_MAX];
	if (snprintf(path, sizeof(path), "%s/stop", root) >= (int)sizeof(path)) {
		return false;
	}
	struct stat st;
	return stat(path, &st) == 0;
}

/* ---- Quarantine & Crash Sentinel Recovery ---- */

static inline void
rw_prewarm_quarantine_init(struct rw_prewarm_quarantine *q, const char *air_id)
{
	memset(q, 0, sizeof(*q));
	rw_prewarm_sanitize_token(air_id, q->air_id, sizeof(q->air_id), "none");
}

static inline void
rw_prewarm_quarantine_free(struct rw_prewarm_quarantine *q)
{
	rw_prewarm_dlist_free(&q->entries);
	rw_prewarm_dlist_free(&q->suspects);
	rw_prewarm_dlist_free(&q->libraries);
	memset(q, 0, sizeof(*q));
}

static inline bool
rw_prewarm_quarantine_blocks(const struct rw_prewarm_quarantine *q,
    const uint8_t key[RW_PREWARM_SHA_BYTES], const struct rw_prewarm_digest_list *blobs)
{
	if (rw_prewarm_dlist_has(&q->entries, key)) {
		return true;
	}
	if (blobs != NULL) {
		for (size_t i = 0; i < blobs->count; i++) {
			if (rw_prewarm_dlist_has(&q->libraries, blobs->items[i])) {
				return true;
			}
		}
	}
	return false;
}

static inline bool
rw_prewarm_quarantine_load(const char *root, const char *prog, const char *air_id,
    struct rw_prewarm_quarantine *q, bool *cleared_stale)
{
	if (cleared_stale != NULL) {
		*cleared_stale = false;
	}
	rw_prewarm_quarantine_init(q, air_id);
	char prog_safe[RW_PREWARM_PROG_MAX], path[PATH_MAX];
	rw_prewarm_sanitize_prog(prog, prog_safe);
	if (snprintf(path, sizeof(path), "%s/state/%s.quarantine", root, prog_safe) >=
	    (int)sizeof(path)) {
		return false;
	}
	uint8_t *buf = NULL;
	size_t len = 0;
	if (!rw_prewarm_read_file(path, 1u << 20, &buf, &len)) {
		return errno == ENOENT;
	}
	char *p = (char *)buf;
	char stored_air[RW_PREWARM_ID_MAX] = "";
	while (*p != '\0') {
		char *nl = strchr(p, '\n');
		if (nl != NULL) {
			*nl = '\0';
		}
		if (strncmp(p, "air ", 4u) == 0) {
			rw_prewarm_sanitize_token(p + 4u, stored_air, sizeof(stored_air), "none");
			if (rw_prewarm_id_usable(q->air_id) && rw_prewarm_id_usable(stored_air) &&
			    strcmp(stored_air, q->air_id) != 0) {
				/* Compiler identity changed: clear stale quarantine for a fresh pass. */
				free(buf);
				rw_prewarm_quarantine_free(q);
				rw_prewarm_quarantine_init(q, air_id);
				(void)unlink(path);
				if (cleared_stale != NULL) {
					*cleared_stale = true;
				}
				return true;
			}
		} else if (strncmp(p, "entry ", 6u) == 0) {
			uint8_t d[RW_PREWARM_SHA_BYTES];
			if (rw_prewarm_hex_decode(p + 6u, d)) {
				(void)rw_prewarm_dlist_add_unique(&q->entries, d);
			}
		} else if (strncmp(p, "suspect ", 8u) == 0) {
			uint8_t d[RW_PREWARM_SHA_BYTES];
			if (rw_prewarm_hex_decode(p + 8u, d)) {
				(void)rw_prewarm_dlist_add_unique(&q->suspects, d);
			}
		} else if (strncmp(p, "library ", 8u) == 0) {
			uint8_t d[RW_PREWARM_SHA_BYTES];
			if (rw_prewarm_hex_decode(p + 8u, d)) {
				(void)rw_prewarm_dlist_add_unique(&q->libraries, d);
			}
		}
		if (nl == NULL) {
			break;
		}
		p = nl + 1;
	}
	free(buf);
	return true;
}

static inline bool
rw_prewarm_quarantine_save(const char *root, const char *prog,
    const struct rw_prewarm_quarantine *q)
{
	char prog_safe[RW_PREWARM_PROG_MAX], path[PATH_MAX];
	rw_prewarm_sanitize_prog(prog, prog_safe);
	if (!rw_prewarm_ensure_dirs(root, prog_safe) ||
	    snprintf(path, sizeof(path), "%s/state/%s.quarantine", root, prog_safe) >=
	    (int)sizeof(path)) {
		return false;
	}
	size_t lines = 1u + q->entries.count + q->suspects.count + q->libraries.count;
	size_t cap = lines * 80u + 128u;
	char *text = (char *)malloc(cap);
	if (text == NULL) {
		return false;
	}
	size_t off = 0;
	int n = snprintf(text + off, cap - off, "air %s\n", q->air_id);
	if (n < 0 || (size_t)n >= cap - off) {
		free(text);
		return false;
	}
	off += (size_t)n;
	char hex[RW_PREWARM_HEX_LEN];
	for (size_t i = 0; i < q->entries.count; i++) {
		rw_prewarm_hex_encode(q->entries.items[i], hex);
		off += (size_t)snprintf(text + off, cap - off, "entry %s\n", hex);
	}
	for (size_t i = 0; i < q->suspects.count; i++) {
		rw_prewarm_hex_encode(q->suspects.items[i], hex);
		off += (size_t)snprintf(text + off, cap - off, "suspect %s\n", hex);
	}
	for (size_t i = 0; i < q->libraries.count; i++) {
		rw_prewarm_hex_encode(q->libraries.items[i], hex);
		off += (size_t)snprintf(text + off, cap - off, "library %s\n", hex);
	}
	bool ok = rw_prewarm_atomic_write(path, text, off, true);
	free(text);
	return ok;
}

static inline bool
rw_prewarm_sentinel_write(const char *root, const char *prog, const char *air_id,
    const uint8_t key[RW_PREWARM_SHA_BYTES], const struct rw_prewarm_digest_list *blobs)
{
	char prog_safe[RW_PREWARM_PROG_MAX], air_safe[RW_PREWARM_ID_MAX], path[PATH_MAX];
	rw_prewarm_sanitize_prog(prog, prog_safe);
	rw_prewarm_sanitize_token(air_id, air_safe, sizeof(air_safe), "none");
	if (snprintf(path, sizeof(path), "%s/state/%s.current", root, prog_safe) >=
	    (int)sizeof(path)) {
		return false;
	}
	size_t nblobs = blobs != NULL ? blobs->count : 0u;
	size_t cap = (nblobs + 3u) * 80u + 128u;
	char *text = (char *)malloc(cap);
	if (text == NULL) {
		return false;
	}
	char hex[RW_PREWARM_HEX_LEN];
	rw_prewarm_hex_encode(key, hex);
	size_t off = (size_t)snprintf(text, cap, "air %s\nentry %s\n", air_safe, hex);
	for (size_t i = 0; i < nblobs; i++) {
		rw_prewarm_hex_encode(blobs->items[i], hex);
		off += (size_t)snprintf(text + off, cap - off, "blob %s\n", hex);
	}
	bool ok = rw_prewarm_atomic_write(path, text, off, true);
	free(text);
	return ok;
}

static inline bool
rw_prewarm_sentinel_clear(const char *root, const char *prog)
{
	char prog_safe[RW_PREWARM_PROG_MAX], path[PATH_MAX];
	rw_prewarm_sanitize_prog(prog, prog_safe);
	if (snprintf(path, sizeof(path), "%s/state/%s.current", root, prog_safe) >=
	    (int)sizeof(path)) {
		return false;
	}
	return unlink(path) == 0 || errno == ENOENT;
}

static inline void
rw_prewarm_purge_quarantined_entries(const char *root, const char *prog_safe,
    const struct rw_prewarm_quarantine *q)
{
	char dir_path[PATH_MAX];
	if (snprintf(dir_path, sizeof(dir_path), "%s/entries/%s", root, prog_safe) >=
	    (int)sizeof(dir_path)) {
		return;
	}
	DIR *dir = opendir(dir_path);
	if (dir == NULL) {
		return;
	}
	struct dirent *de;
	while ((de = readdir(dir)) != NULL) {
		if (de->d_name[0] == '.' || strstr(de->d_name, ".tmp.") != NULL) {
			continue;
		}
		uint8_t key[RW_PREWARM_SHA_BYTES];
		if (!rw_prewarm_hex_decode(de->d_name, key)) {
			continue;
		}
		char fpath[PATH_MAX];
		if (snprintf(fpath, sizeof(fpath), "%s/%s", dir_path, de->d_name) >=
		    (int)sizeof(fpath)) {
			continue;
		}
		if (rw_prewarm_dlist_has(&q->entries, key)) {
			(void)unlink(fpath);
			continue;
		}
		if (q->libraries.count == 0) {
			continue;
		}
		uint8_t *buf = NULL;
		size_t blen = 0;
		if (!rw_prewarm_read_file(fpath, RW_PREWARM_MAX_ENTRY, &buf, &blen)) {
			continue;
		}
		struct rw_prewarm_entry e;
		if (rw_prewarm_entry_parse_meta(buf, blen, 0u, &e)) {
			struct rw_prewarm_digest_list blobs = { 0 };
			if (rw_prewarm_entry_collect_blobs(&e, &blobs) &&
			    rw_prewarm_quarantine_blocks(q, key, &blobs)) {
				(void)unlink(fpath);
			}
			rw_prewarm_dlist_free(&blobs);
			rw_prewarm_entry_free(&e);
		}
		free(buf);
	}
	closedir(dir);
}

/*
 * Startup crash recovery with strict write order:
 *   1. Persist updated state/<prog>.quarantine (atomic tmp + fsync + rename).
 *      If this fails, leave current untouched and return RW_RECOVER_FAILED (fail closed).
 *   2. Delete crashed entry and any entries referencing newly quarantined libraries.
 *   3. Unlink state/<prog>.current last.
 * Idempotent if interrupted between steps 1 and 3: an entry already present in q->entries
 * is never re-struck against its blobs.
 */
static inline enum rw_prewarm_recover_status
rw_prewarm_recover(const char *root, const char *prog, const char *air_id,
    struct rw_prewarm_quarantine *q)
{
	char prog_safe[RW_PREWARM_PROG_MAX], cur_path[PATH_MAX];
	rw_prewarm_sanitize_prog(prog, prog_safe);
	if (!rw_prewarm_quarantine_load(root, prog_safe, air_id, q, NULL)) {
		return RW_RECOVER_FAILED;
	}
	if (snprintf(cur_path, sizeof(cur_path), "%s/state/%s.current", root, prog_safe) >=
	    (int)sizeof(cur_path)) {
		return RW_RECOVER_FAILED;
	}
	struct stat st;
	if (stat(cur_path, &st) != 0) {
		return errno == ENOENT ? RW_RECOVER_CLEAN : RW_RECOVER_FAILED;
	}

	uint8_t *buf = NULL;
	size_t len = 0;
	if (!rw_prewarm_read_file(cur_path, 256u << 10, &buf, &len)) {
		return RW_RECOVER_FAILED;
	}
	char cur_air[RW_PREWARM_ID_MAX] = "";
	uint8_t crashed_key[RW_PREWARM_SHA_BYTES] = { 0 };
	bool have_entry = false;
	struct rw_prewarm_digest_list crashed_blobs = { 0 };

	char *p = (char *)buf;
	while (*p != '\0') {
		char *nl = strchr(p, '\n');
		if (nl != NULL) {
			*nl = '\0';
		}
		if (strncmp(p, "air ", 4u) == 0) {
			rw_prewarm_sanitize_token(p + 4u, cur_air, sizeof(cur_air), "none");
		} else if (strncmp(p, "entry ", 6u) == 0) {
			have_entry = rw_prewarm_hex_decode(p + 6u, crashed_key);
		} else if (strncmp(p, "blob ", 5u) == 0) {
			uint8_t b[RW_PREWARM_SHA_BYTES];
			if (rw_prewarm_hex_decode(p + 5u, b)) {
				(void)rw_prewarm_dlist_add_unique(&crashed_blobs, b);
			}
		}
		if (nl == NULL) {
			break;
		}
		p = nl + 1;
	}
	free(buf);

	if (!have_entry) {
		rw_prewarm_dlist_free(&crashed_blobs);
		return RW_RECOVER_FAILED;
	}
	if (rw_prewarm_id_usable(q->air_id) && rw_prewarm_id_usable(cur_air) &&
	    strcmp(cur_air, q->air_id) != 0) {
		/* Crash happened under an older compiler build; clear obsolete sentinel only. */
		rw_prewarm_dlist_free(&crashed_blobs);
		return rw_prewarm_sentinel_clear(root, prog_safe) ?
		    RW_RECOVER_CLEAN : RW_RECOVER_FAILED;
	}

	if (!rw_prewarm_dlist_has(&q->entries, crashed_key)) {
		if (!rw_prewarm_dlist_add_unique(&q->entries, crashed_key)) {
			rw_prewarm_dlist_free(&crashed_blobs);
			return RW_RECOVER_FAILED;
		}
		for (size_t i = 0; i < crashed_blobs.count; i++) {
			const uint8_t *b = crashed_blobs.items[i];
			if (rw_prewarm_dlist_has(&q->libraries, b)) {
				continue;
			}
			if (rw_prewarm_dlist_has(&q->suspects, b)) {
				rw_prewarm_dlist_remove(&q->suspects, b);
				if (!rw_prewarm_dlist_add_unique(&q->libraries, b)) {
					rw_prewarm_dlist_free(&crashed_blobs);
					return RW_RECOVER_FAILED;
				}
			} else if (!rw_prewarm_dlist_add_unique(&q->suspects, b)) {
				rw_prewarm_dlist_free(&crashed_blobs);
				return RW_RECOVER_FAILED;
			}
		}
	}
	rw_prewarm_dlist_free(&crashed_blobs);

	/* Step 1: persist quarantine atomically before deleting entries or unlinking current. */
	if (!rw_prewarm_quarantine_save(root, prog_safe, q)) {
		return RW_RECOVER_FAILED;
	}
	/* Step 2: remove the crashed entry and all entries referencing quarantined libraries. */
	rw_prewarm_purge_quarantined_entries(root, prog_safe, q);
	/* Step 3: unlink sentinel last. */
	if (!rw_prewarm_sentinel_clear(root, prog_safe)) {
		return RW_RECOVER_FAILED;
	}
	return RW_RECOVER_QUARANTINED;
}

/* ---- Entry listing (newest-used first for prewarm replay) ---- */

static inline int
rw_prewarm_cmp_dir_desc(const void *a, const void *b)
{
	const struct rw_prewarm_dir_entry *da = (const struct rw_prewarm_dir_entry *)a;
	const struct rw_prewarm_dir_entry *db = (const struct rw_prewarm_dir_entry *)b;
	if (da->mtime != db->mtime) {
		return da->mtime > db->mtime ? -1 : 1;
	}
	return strcmp(da->key_hex, db->key_hex);
}

static inline size_t
rw_prewarm_list_entries(const char *root, const char *prog,
    struct rw_prewarm_dir_entry **out_items)
{
	*out_items = NULL;
	char prog_safe[RW_PREWARM_PROG_MAX], dir_path[PATH_MAX];
	rw_prewarm_sanitize_prog(prog, prog_safe);
	if (snprintf(dir_path, sizeof(dir_path), "%s/entries/%s", root, prog_safe) >=
	    (int)sizeof(dir_path)) {
		return 0;
	}
	DIR *dir = opendir(dir_path);
	if (dir == NULL) {
		return 0;
	}
	struct rw_prewarm_dir_entry *items = NULL;
	size_t count = 0, cap = 0;
	struct dirent *de;
	while ((de = readdir(dir)) != NULL) {
		uint8_t dummy[RW_PREWARM_SHA_BYTES];
		if (!rw_prewarm_hex_decode(de->d_name, dummy)) {
			continue;
		}
		char fpath[PATH_MAX];
		struct stat st;
		if (snprintf(fpath, sizeof(fpath), "%s/%s", dir_path, de->d_name) >=
		    (int)sizeof(fpath) || lstat(fpath, &st) != 0 || !S_ISREG(st.st_mode)) {
			continue;
		}
		if (count == cap) {
			size_t ncap = cap != 0 ? cap * 2u : 64u;
			struct rw_prewarm_dir_entry *grown = (struct rw_prewarm_dir_entry *)realloc(
			    items, ncap * sizeof(*grown));
			if (grown == NULL) {
				break;
			}
			items = grown;
			cap = ncap;
		}
		memcpy(items[count].key_hex, de->d_name, RW_PREWARM_HEX_LEN);
		items[count].mtime = st.st_mtime;
		count++;
	}
	closedir(dir);
	if (count > 1u) {
		qsort(items, count, sizeof(*items), rw_prewarm_cmp_dir_desc);
	}
	*out_items = items;
	return count;
}

/* ---- 3-stage bounded LRU storage pruner ---- */

struct rw_prune_blob {
	uint8_t sha[RW_PREWARM_SHA_BYTES];
	char name[RW_PREWARM_HEX_LEN];
	uint64_t size;
	time_t mtime;
	uint32_t refcount;
	bool deleted;
	bool grace_keep;
};

struct rw_prune_entry {
	char *path;
	uint64_t size;
	time_t mtime;
	uint32_t *blob_idxs;
	uint32_t nblobs;
};

static inline int
rw_prune_cmp_blob_sha(const void *a, const void *b)
{
	const struct rw_prune_blob *ba = (const struct rw_prune_blob *)a;
	const struct rw_prune_blob *bb = (const struct rw_prune_blob *)b;
	return memcmp(ba->sha, bb->sha, RW_PREWARM_SHA_BYTES);
}

static inline int
rw_prune_cmp_blob_idx_mtime(const void *a, const void *b)
{
	const struct rw_prune_blob *ba = *(const struct rw_prune_blob *const *)a;
	const struct rw_prune_blob *bb = *(const struct rw_prune_blob *const *)b;
	if (ba->mtime != bb->mtime) {
		return ba->mtime < bb->mtime ? -1 : 1;
	}
	return strcmp(ba->name, bb->name);
}

static inline int
rw_prune_cmp_entry_mtime(const void *a, const void *b)
{
	const struct rw_prune_entry *ea = (const struct rw_prune_entry *)a;
	const struct rw_prune_entry *eb = (const struct rw_prune_entry *)b;
	if (ea->mtime != eb->mtime) {
		return ea->mtime < eb->mtime ? -1 : 1;
	}
	return strcmp(ea->path, eb->path);
}

static inline bool
rw_prewarm_prune(const char *root, const struct rw_prewarm_limits *lim_in,
    struct rw_prewarm_prune_stats *stats_out)
{
	struct rw_prewarm_limits lim = lim_in != NULL ? *lim_in : rw_prewarm_default_limits();
	if (lim.low_water_bytes > lim.high_water_bytes) {
		lim.low_water_bytes = lim.high_water_bytes;
	}
	uint64_t now = lim.now_sec != 0 ? lim.now_sec : (uint64_t)time(NULL);
	struct rw_prewarm_prune_stats st = { 0 };
	if (stats_out != NULL) {
		*stats_out = st;
	}

	char lock_path[PATH_MAX];
	if (!rw_prewarm_ensure_dirs(root, NULL) ||
	    snprintf(lock_path, sizeof(lock_path), "%s/state/.prune.lock", root) >=
	    (int)sizeof(lock_path)) {
		return false;
	}
	int lfd = open(lock_path, O_RDWR | O_CREAT | O_CLOEXEC, 0666);
	if (lfd < 0) {
		return false;
	}
	(void)fchmod(lfd, 0666);
	if (flock(lfd, LOCK_EX | LOCK_NB) != 0) {
		bool other = errno == EWOULDBLOCK;
		close(lfd);
		return other;
	}

	/* Gather sizes and ages first. A recent store below the high-water mark
	 * needs no entry reads, metadata decoding, or blob reference counts. */
	struct rw_prune_blob *blobs = NULL;
	struct rw_prune_entry *entries = NULL;
	size_t nblobs = 0, bcap = 0, nentries = 0, ecap = 0;
	uint64_t total_bytes = 0;
	bool complete = false, aged = false;
	char blobs_dir[PATH_MAX], entries_dir[PATH_MAX];
	DIR *bd = NULL, *ed = NULL, *pd = NULL;
	struct dirent *de, *pde;
	if (snprintf(blobs_dir, sizeof(blobs_dir), "%s/blobs", root) >= (int)sizeof(blobs_dir) ||
	    !(bd = opendir(blobs_dir)))
		goto finish;
	while ((errno = 0, de = readdir(bd)) != NULL) {
		uint8_t sha[RW_PREWARM_SHA_BYTES];
		if (!rw_prewarm_hex_decode(de->d_name, sha))
			continue;
		char bp[PATH_MAX];
		struct stat sb;
		if (snprintf(bp, sizeof(bp), "%s/%s", blobs_dir, de->d_name) >= (int)sizeof(bp) ||
		    lstat(bp, &sb) != 0)
			goto finish;
		if (!S_ISREG(sb.st_mode))
			continue;
		if (nblobs == bcap) {
			size_t nc = bcap ? bcap * 2u : 64u;
			struct rw_prune_blob *g = realloc(blobs, nc * sizeof(*g));
			if (!g)
				goto finish;
			blobs = g;
			bcap = nc;
		}
		struct rw_prune_blob *b = &blobs[nblobs++];
		*b = (struct rw_prune_blob){ .size = (uint64_t)sb.st_size, .mtime = sb.st_mtime };
		memcpy(b->sha, sha, sizeof(b->sha));
		memcpy(b->name, de->d_name, sizeof(b->name));
		total_bytes += b->size;
		uint64_t age = now > (uint64_t)b->mtime ? now - (uint64_t)b->mtime : 0u;
		aged |= age >= lim.orphan_old_sec;
	}
	if (errno)
		goto finish;
	closedir(bd);
	bd = NULL;

	if (snprintf(entries_dir, sizeof(entries_dir), "%s/entries", root) >= (int)sizeof(entries_dir) ||
	    !(ed = opendir(entries_dir)))
		goto finish;
	while ((errno = 0, pde = readdir(ed)) != NULL) {
		if (!strcmp(pde->d_name, ".") || !strcmp(pde->d_name, "..") ||
		    (pde->d_type != DT_DIR && pde->d_type != DT_UNKNOWN))
			continue;
		char pdir[PATH_MAX];
		if (snprintf(pdir, sizeof(pdir), "%s/%s", entries_dir, pde->d_name) >= (int)sizeof(pdir) ||
		    !(pd = opendir(pdir)))
			goto finish;
		while ((errno = 0, de = readdir(pd)) != NULL) {
			uint8_t dummy[RW_PREWARM_SHA_BYTES];
			if (!rw_prewarm_hex_decode(de->d_name, dummy))
				continue;
			char ep[PATH_MAX];
			struct stat se;
			if (snprintf(ep, sizeof(ep), "%s/%s", pdir, de->d_name) >= (int)sizeof(ep) ||
			    lstat(ep, &se) != 0)
				goto finish;
			if (!S_ISREG(se.st_mode))
				continue;
			if (nentries == ecap) {
				size_t nc = ecap ? ecap * 2u : 64u;
				struct rw_prune_entry *g = realloc(entries, nc * sizeof(*g));
				if (!g)
					goto finish;
				entries = g;
				ecap = nc;
			}
			struct rw_prune_entry *pe = &entries[nentries++];
			*pe = (struct rw_prune_entry){ .path = strdup(ep),
			    .size = (uint64_t)se.st_size, .mtime = se.st_mtime };
			if (!pe->path)
				goto finish;
			total_bytes += pe->size;
		}
		if (errno)
			goto finish;
		closedir(pd);
		pd = NULL;
	}
	if (errno)
		goto finish;
	closedir(ed);
	ed = NULL;
	st.bytes_before = total_bytes;
	if (!aged && total_bytes <= lim.high_water_bytes) {
		complete = true;
		goto finish;
	}

	/* Never classify a blob as orphaned from an incomplete inventory. */
	if (nblobs > 1u)
		qsort(blobs, nblobs, sizeof(*blobs), rw_prune_cmp_blob_sha);
	for (size_t i = 0; nblobs && i < nentries; i++) {
		struct rw_prune_entry *pe = &entries[i];
		uint8_t *ebuf = NULL;
		size_t elen = 0;
		if (!rw_prewarm_read_file(pe->path, RW_PREWARM_MAX_ENTRY, &ebuf, &elen))
			goto finish;
		struct rw_prewarm_entry parsed;
		errno = 0;
		if (!rw_prewarm_entry_parse_meta(ebuf, elen, 0u, &parsed)) {
			bool oom = errno == ENOMEM;
			free(ebuf);
			if (oom)
				goto finish;
			continue; /* A malformed record cannot be replayed. */
		}
		free(ebuf);
		struct rw_prewarm_digest_list refs = { 0 };
		bool ok = rw_prewarm_entry_collect_blobs(&parsed, &refs);
		rw_prewarm_entry_free(&parsed);
		if (ok && refs.count)
			pe->blob_idxs = malloc(refs.count * sizeof(*pe->blob_idxs));
		if (!ok || (refs.count && !pe->blob_idxs)) {
			rw_prewarm_dlist_free(&refs);
			goto finish;
		}
		for (size_t r = 0; r < refs.count; r++) {
			struct rw_prune_blob key;
			memcpy(key.sha, refs.items[r], sizeof(key.sha));
			struct rw_prune_blob *hit = bsearch(&key, blobs, nblobs,
			    sizeof(*blobs), rw_prune_cmp_blob_sha);
			if (hit) {
				hit->refcount++;
				pe->blob_idxs[pe->nblobs++] = (uint32_t)(hit - blobs);
			}
		}
		rw_prewarm_dlist_free(&refs);
	}
	complete = true;

	/* Stage 1: remove unreferenced blobs older than orphan_old_sec unconditionally. */
	for (size_t i = 0; i < nblobs; i++) {
		if (blobs[i].refcount != 0) {
			continue;
		}
		uint64_t age = now > (uint64_t)blobs[i].mtime ?
		    now - (uint64_t)blobs[i].mtime : 0u;
		if (age >= lim.orphan_old_sec) {
			char bp[PATH_MAX];
			if (snprintf(bp, sizeof(bp), "%s/%s", blobs_dir, blobs[i].name) <
			    (int)sizeof(bp) && (unlink(bp) == 0 || errno == ENOENT)) {
				blobs[i].deleted = true;
				total_bytes -= blobs[i].size;
				st.stage1_orphans++;
			}
		}
	}

	/* Stage 2: above high-water, evict remaining orphans oldest-first with recent-blob grace. */
	if (total_bytes > lim.high_water_bytes) {
		struct rw_prune_blob **orphans = NULL;
		size_t norphans = 0;
		for (size_t i = 0; i < nblobs; i++) {
			if (blobs[i].refcount == 0 && !blobs[i].deleted) {
				norphans++;
			}
		}
		if (norphans != 0) {
			orphans = (struct rw_prune_blob **)malloc(norphans * sizeof(*orphans));
			if (orphans != NULL) {
				size_t k = 0;
				for (size_t i = 0; i < nblobs; i++) {
					if (blobs[i].refcount == 0 && !blobs[i].deleted) {
						orphans[k++] = &blobs[i];
					}
				}
				qsort(orphans, norphans, sizeof(*orphans),
				    rw_prune_cmp_blob_idx_mtime);
				uint64_t grace_used = 0;
				for (size_t i = norphans; i > 0; i--) {
					struct rw_prune_blob *b = orphans[i - 1u];
					uint64_t age = now > (uint64_t)b->mtime ?
					    now - (uint64_t)b->mtime : 0u;
					if (age < lim.recent_grace_sec &&
					    grace_used + b->size <= lim.recent_grace_bytes) {
						b->grace_keep = true;
						grace_used += b->size;
					}
				}
				for (int pass = 0; pass < 2 && total_bytes > lim.low_water_bytes;
				     pass++) {
					for (size_t i = 0; i < norphans &&
					     total_bytes > lim.low_water_bytes; i++) {
						struct rw_prune_blob *b = orphans[i];
						if (b->deleted || (pass == 0 && b->grace_keep)) {
							continue;
						}
						char bp[PATH_MAX];
						if (snprintf(bp, sizeof(bp), "%s/%s", blobs_dir,
						    b->name) < (int)sizeof(bp) &&
						    (unlink(bp) == 0 || errno == ENOENT)) {
							b->deleted = true;
							total_bytes -= b->size;
							st.stage2_orphans++;
						}
					}
				}
				free(orphans);
			}
		}

		/* Stage 3: if still above low-water, evict oldest entries + zero-refcount blobs. */
		if (total_bytes > lim.low_water_bytes && nentries != 0) {
			qsort(entries, nentries, sizeof(*entries), rw_prune_cmp_entry_mtime);
			for (size_t i = 0; i < nentries && total_bytes > lim.low_water_bytes; i++) {
				struct rw_prune_entry *pe = &entries[i];
				if (unlink(pe->path) == 0 || errno == ENOENT) {
					total_bytes -= pe->size;
					st.stage3_entries++;
					for (uint32_t j = 0; j < pe->nblobs; j++) {
						struct rw_prune_blob *b = &blobs[pe->blob_idxs[j]];
						if (b->refcount > 0 && --b->refcount == 0 &&
						    !b->deleted) {
							char bp[PATH_MAX];
							if (snprintf(bp, sizeof(bp), "%s/%s",
							    blobs_dir, b->name) < (int)sizeof(bp) &&
							    (unlink(bp) == 0 || errno == ENOENT)) {
								b->deleted = true;
								total_bytes -= b->size;
								st.stage3_blobs++;
							}
						}
					}
				}
			}
		}
	}

finish:
	if (pd) closedir(pd);
	if (ed) closedir(ed);
	if (bd) closedir(bd);
	st.bytes_after = total_bytes;
	if (stats_out != NULL) {
		*stats_out = st;
	}
	for (size_t i = 0; i < nentries; i++) {
		free(entries[i].path);
		free(entries[i].blob_idxs);
	}
	free(entries);
	free(blobs);
	(void)flock(lfd, LOCK_UN);
	close(lfd);
	return complete;
}

#endif /* ANNIBALEMETAL_PREWARM_POLICY_H */
