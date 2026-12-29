/*
 * Pipeline harvest and prewarm replay, included into annibalemetal.m after the pipeline cache.
 *
 * Uses annibalemetal_prewarm_store.h for:
 *   - Content-addressed blobs/<sha256> deduplication across entries and processes.
 *   - Compact ANNHARV2 entry records under entries/<prog>/<key> (loaded one entry at a time).
 *   - Crash isolation via atomic state/<prog>.current sentinels and state/<prog>.quarantine
 *     (1-crash entry quarantine, 2-crash whole-library quarantine, idempotent recovery,
 *     fail-closed on write error, clean exit gate preventing false quarantine on exit).
 *   - 3-stage bounded LRU storage pruner (128 MiB high-water -> 96 MiB low-water).
 *   - Low-priority background worker (QOS_CLASS_BACKGROUND) yielding to foreground compiles
 *     and frame commits, plus narrowed GPU compiler identity in cache-key/quarantine.
 *
 * ANNIBALE_HARVEST_OFF and ANNIBALE_PREWARM_OFF disable the halves; both default on.
 * ANNIBALE_PREWARM_DIR overrides the store root (default /private/var/db/annibale-pipeharvest).
 */
#include <dispatch/dispatch.h>
#include <pthread.h>
#include <time.h>

#include "annibalemetal_prewarm_policy.h"

/* Foreground render/compute pipeline compile counter; prewarm yields while > 0. */
static volatile unsigned rw_fg_compile_active;

static inline void
rw_fg_compile_enter(void)
{
	__atomic_add_fetch(&rw_fg_compile_active, 1u, __ATOMIC_ACQ_REL);
}

static inline void
rw_fg_compile_leave(void)
{
	__atomic_sub_fetch(&rw_fg_compile_active, 1u, __ATOMIC_ACQ_REL);
}

static inline bool
rw_prewarm_fg_busy(void)
{
	return __atomic_load_n(&rw_fg_compile_active, __ATOMIC_ACQUIRE) != 0 ||
	    __atomic_load_n(&commit_in_flight, __ATOMIC_ACQUIRE) != 0;
}

static const char *
rw_prewarm_root_dir(void)
{
	const char *env = getenv("ANNIBALE_PREWARM_DIR");
	return (env != NULL && env[0] != '\0') ? env : RW_PREWARM_DEFAULT_DIR;
}

/* Narrowed GPU compiler/driver identity supplied by AnnibaleMetalDevice init. */
static char rw_prewarm_air_id[RW_PREWARM_ID_MAX] = "none";
static char rw_prewarm_drv_id[RW_PREWARM_ID_MAX] = "none";

static pthread_mutex_t rw_harvest_lock = PTHREAD_MUTEX_INITIALIZER;
static bool rw_harvest_off, rw_harvest_ready;
static struct rw_prewarm_quarantine rw_harvest_quarantine;
static unsigned char (*rw_harvest_keys)[CC_SHA256_DIGEST_LENGTH];
static unsigned rw_harvest_nkeys;
static unsigned char (*rw_touched_keys)[CC_SHA256_DIGEST_LENGTH];
static unsigned rw_touched_nkeys;
static bool rw_harvest_prune_active;
#define RW_HARVEST_PRUNE_INTERVAL 64u

static volatile int rw_prewarm_stopping;
static pthread_mutex_t rw_prewarm_exit_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t rw_prewarm_exit_cond = PTHREAD_COND_INITIALIZER;
static bool rw_prewarm_in_compile;

/* Never scan the shared pipeline store on a renderer's pipeline-creation
 * thread. One background job serves harvest and replay together. A request
 * made after the scan starts needs a fresh pass, not another worker.
 * This lock never covers cache I/O, a graphics call, or a dispatch. */
static pthread_mutex_t rw_prune_lock = PTHREAD_MUTEX_INITIALIZER;
static bool rw_prune_active, rw_prune_pending;

static void
rw_prune_worker(void *unused)
{
	(void)unused;
	for (;;) {
		pthread_mutex_lock(&rw_prune_lock);
		if (!rw_prune_pending ||
		    __atomic_load_n(&rw_prewarm_stopping, __ATOMIC_ACQUIRE)) {
			rw_prune_active = rw_prune_pending = false;
			pthread_mutex_unlock(&rw_prune_lock);
			return;
		}
		rw_prune_pending = false;
		pthread_mutex_unlock(&rw_prune_lock);

		struct rw_prewarm_prune_stats pst;
		if (rw_prewarm_prune(rw_prewarm_root_dir(), NULL, &pst) &&
		    (pst.stage1_orphans || pst.stage2_orphans || pst.stage3_entries)) {
			rw_print("prewarm prune: %llu -> %llu bytes (s1=%u s2=%u s3_entries=%u "
				 "s3_blobs=%u)\n",
				 (unsigned long long)pst.bytes_before,
				 (unsigned long long)pst.bytes_after,
				 pst.stage1_orphans, pst.stage2_orphans,
				 pst.stage3_entries, pst.stage3_blobs);
		}
	}
}

static void
rw_request_prune(bool after_write)
{
	static unsigned writes;
	bool enqueue = false;
	pthread_mutex_lock(&rw_prune_lock);
	if (!__atomic_load_n(&rw_prewarm_stopping, __ATOMIC_ACQUIRE) &&
	    (!after_write || ++writes >= 64u)) {
		if (after_write) {
			writes = 0;
		}
		rw_prune_pending = true;
		enqueue = !rw_prune_active;
		rw_prune_active = true;
	}
	pthread_mutex_unlock(&rw_prune_lock);
	if (enqueue) {
		dispatch_async_f(dispatch_get_global_queue(QOS_CLASS_BACKGROUND, 0),
		    NULL, rw_prune_worker);
	}
}

static void
rw_prewarm_set_identity(const char *air_uuid, const char *drv_uuid)
{
	pthread_mutex_lock(&rw_harvest_lock);
	rw_prewarm_sanitize_token(air_uuid, rw_prewarm_air_id, sizeof(rw_prewarm_air_id), "none");
	rw_prewarm_sanitize_token(drv_uuid, rw_prewarm_drv_id, sizeof(rw_prewarm_drv_id), "none");
	pthread_mutex_unlock(&rw_harvest_lock);
}

static void
rw_prewarm_copy_identity(char air_out[RW_PREWARM_ID_MAX], char drv_out[RW_PREWARM_ID_MAX])
{
	pthread_mutex_lock(&rw_harvest_lock);
	memcpy(air_out, rw_prewarm_air_id, RW_PREWARM_ID_MAX);
	memcpy(drv_out, rw_prewarm_drv_id, RW_PREWARM_ID_MAX);
	pthread_mutex_unlock(&rw_harvest_lock);
}

static void
rw_prewarm_remove_legacy_harvest(const char *root, const char *prog)
{
	char legacy[PATH_MAX];
	if (snprintf(legacy, sizeof(legacy), "%s/%s.harvest", root, prog) < (int)sizeof(legacy)) {
		(void)unlink(legacy);
	}
}

static void
rw_harvest_open(void)
{
	const char *root = rw_prewarm_root_dir();
	char prog[RW_PREWARM_PROG_MAX];

	if (getenv("ANNIBALE_HARVEST_OFF") != NULL) {
		rw_harvest_off = true;
		return;
	}
	rw_prewarm_sanitize_prog(getprogname(), prog);
	if (!rw_prewarm_ensure_dirs(root, prog)) {
		rw_print("prewarm harvest: cannot prepare %s: %s\n", root, strerror(errno));
		rw_harvest_off = true;
		return;
	}
	rw_harvest_keys = calloc(RW_PREWARM_MAX_ENTRIES_PER_PROG, sizeof(*rw_harvest_keys));
	rw_touched_keys = calloc(RW_PREWARM_MAX_ENTRIES_PER_PROG, sizeof(*rw_touched_keys));
	if (rw_harvest_keys == NULL || rw_touched_keys == NULL) {
		free(rw_harvest_keys);
		free(rw_touched_keys);
		rw_harvest_keys = NULL;
		rw_touched_keys = NULL;
		rw_harvest_off = true;
		return;
	}
	(void)rw_prewarm_sync_cache_key(root, rw_prewarm_air_id, rw_prewarm_drv_id);
	(void)rw_prewarm_quarantine_load(root, prog, rw_prewarm_air_id,
	    &rw_harvest_quarantine, NULL);
	rw_prewarm_remove_legacy_harvest(root, prog);
}

/* Refresh an active entry's mtime once per boot so Stage 3 LRU keeps hot pipelines. */
static void
rw_harvest_touch(const unsigned char key[CC_SHA256_DIGEST_LENGTH])
{
	pthread_mutex_lock(&rw_harvest_lock);
	if (!rw_harvest_ready) {
		rw_harvest_ready = true;
		rw_harvest_open();
	}
	if (rw_harvest_off || rw_touched_keys == NULL) {
		pthread_mutex_unlock(&rw_harvest_lock);
		return;
	}
	for (unsigned i = 0; i < rw_touched_nkeys; i++) {
		if (memcmp(rw_touched_keys[i], key, CC_SHA256_DIGEST_LENGTH) == 0) {
			pthread_mutex_unlock(&rw_harvest_lock);
			return;
		}
	}
	if (rw_touched_nkeys < RW_PREWARM_MAX_ENTRIES_PER_PROG) {
		memcpy(rw_touched_keys[rw_touched_nkeys++], key, CC_SHA256_DIGEST_LENGTH);
	}
	const char *root = rw_prewarm_root_dir();
	pthread_mutex_unlock(&rw_harvest_lock);
	rw_prewarm_touch_entry(root, getprogname(), key);
}

static bool
rw_harvest_is_quarantined_locked(const unsigned char key[CC_SHA256_DIGEST_LENGTH],
    const void *vertex_air, size_t vertex_len,
    const void *fragment_air, size_t fragment_len,
    const struct rwa_linked_function *linked, unsigned num_linked)
{
	if (rw_prewarm_dlist_has(&rw_harvest_quarantine.entries, key)) {
		return true;
	}
	if (rw_harvest_quarantine.libraries.count == 0) {
		return false;
	}
	uint8_t sha[RW_PREWARM_SHA_BYTES];
	if (vertex_air != NULL && vertex_len != 0) {
		rw_prewarm_sha256(vertex_air, vertex_len, sha);
		if (rw_prewarm_dlist_has(&rw_harvest_quarantine.libraries, sha)) {
			return true;
		}
	}
	if (fragment_air != NULL && fragment_len != 0) {
		rw_prewarm_sha256(fragment_air, fragment_len, sha);
		if (rw_prewarm_dlist_has(&rw_harvest_quarantine.libraries, sha)) {
			return true;
		}
	}
	for (unsigned i = 0; i < num_linked; i++) {
		for (unsigned j = 0; j < linked[i].num_nodes; j++) {
			const struct rwa_stitch_node *nd = &linked[i].nodes[j];
			if (nd->bitcode != NULL && nd->size != 0) {
				rw_prewarm_sha256(nd->bitcode, nd->size, sha);
				if (rw_prewarm_dlist_has(&rw_harvest_quarantine.libraries, sha)) {
					return true;
				}
			}
		}
	}
	return false;
}

/* The count only increases during this process's lifetime. Combine requests that
 * arrive before the scan starts, then recheck the count for writes during the scan.
 * The job owns only its path and never waits for a Metal device at shutdown. */
static void
rw_harvest_prune(void *context)
{
	char *root = context;
	pthread_mutex_lock(&rw_harvest_lock);
	while (!__atomic_load_n(&rw_prewarm_stopping, __ATOMIC_ACQUIRE)) {
		unsigned generation = rw_harvest_nkeys / RW_HARVEST_PRUNE_INTERVAL;
		pthread_mutex_unlock(&rw_harvest_lock);
		(void)rw_prewarm_prune(root, NULL, NULL);
		pthread_mutex_lock(&rw_harvest_lock);
		if (generation == rw_harvest_nkeys / RW_HARVEST_PRUNE_INTERVAL)
			break;
	}
	rw_harvest_prune_active = false;
	pthread_mutex_unlock(&rw_harvest_lock);
	free(root);
}

/* Called under rw_harvest_lock after a successful entry write. */
static void
rw_harvest_schedule_prune(const char *root)
{
	if (rw_harvest_prune_active || rw_harvest_nkeys % RW_HARVEST_PRUNE_INTERVAL ||
	    __atomic_load_n(&rw_prewarm_stopping, __ATOMIC_ACQUIRE))
		return;
	char *copy = strdup(root);
	if (copy) {
		rw_harvest_prune_active = true;
		dispatch_async_f(dispatch_get_global_queue(QOS_CLASS_BACKGROUND, 0), copy,
		    rw_harvest_prune);
	}
}

static void
rw_harvest_record(const unsigned char key[CC_SHA256_DIGEST_LENGTH],
		  const void *vertex_air, size_t vertex_len, const char *vertex_name,
		  const void *fragment_air, size_t fragment_len, const char *fragment_name,
		  const struct rwa_render_shape *shape,
		  const struct rwa_linked_function *linked, unsigned num_linked)
{
	const char *root = rw_prewarm_root_dir();

	pthread_mutex_lock(&rw_harvest_lock);
	if (!rw_harvest_ready) {
		rw_harvest_ready = true;
		rw_harvest_open();
	}
	if (rw_harvest_off) {
		goto done;
	}
	for (unsigned i = 0; i < rw_harvest_nkeys; i++) {
		if (memcmp(rw_harvest_keys[i], key, CC_SHA256_DIGEST_LENGTH) == 0) {
			goto done;
		}
	}
	if (rw_harvest_is_quarantined_locked(key, vertex_air, vertex_len,
	    fragment_air, fragment_len, linked, num_linked)) {
		goto done;
	}
	if (rw_harvest_nkeys >= RW_PREWARM_MAX_ENTRIES_PER_PROG) {
		static BOOL said;
		if (!said) {
			said = YES;
			rw_print("prewarm harvest: %u records is the per-boot cap; further "
				 "pipelines are not recorded\n", RW_PREWARM_MAX_ENTRIES_PER_PROG);
		}
		goto done;
	}
	if (num_linked > RW_PREWARM_MAX_LINKED) {
		goto done;
	}
	{
		struct rw_prewarm_linked_in lin[RW_PREWARM_MAX_LINKED];
		struct rw_prewarm_node_in *node_bufs[RW_PREWARM_MAX_LINKED] = { NULL };
		bool alloc_ok = true;

		for (unsigned i = 0; i < num_linked; i++) {
			lin[i].name = linked[i].name;
			lin[i].output = linked[i].output;
			lin[i].num_nodes = linked[i].num_nodes;
			if (linked[i].num_nodes == 0 || linked[i].num_nodes > RW_PREWARM_MAX_NODES) {
				alloc_ok = false;
				break;
			}
			node_bufs[i] = calloc(linked[i].num_nodes, sizeof(*node_bufs[i]));
			if (node_bufs[i] == NULL) {
				alloc_ok = false;
				break;
			}
			for (unsigned j = 0; j < linked[i].num_nodes; j++) {
				const struct rwa_stitch_node *sn = &linked[i].nodes[j];
				node_bufs[i][j].function = sn->function;
				node_bufs[i][j].args = sn->args;
				node_bufs[i][j].num_args = sn->num_args;
				node_bufs[i][j].after = sn->after;
				node_bufs[i][j].num_after = sn->num_after;
				node_bufs[i][j].bitcode = sn->bitcode;
				node_bufs[i][j].size = sn->size;
			}
			lin[i].nodes = node_bufs[i];
		}
		bool ok = alloc_ok && rw_prewarm_entry_write(root, getprogname(), key,
		    vertex_air, vertex_len, vertex_name,
		    fragment_air, fragment_len, fragment_name,
		    shape, (uint32_t)sizeof(*shape), lin, num_linked);
		for (unsigned i = 0; i < num_linked; i++) {
			free(node_bufs[i]);
		}
		if (!ok) {
			rw_print("prewarm harvest: entry write failed: %s; recording stops here\n",
				 strerror(errno));
			rw_harvest_off = true;
			goto done;
		}
		memcpy(rw_harvest_keys[rw_harvest_nkeys++], key, CC_SHA256_DIGEST_LENGTH);
		if (rw_touched_nkeys < RW_PREWARM_MAX_ENTRIES_PER_PROG) {
			memcpy(rw_touched_keys[rw_touched_nkeys++], key, CC_SHA256_DIGEST_LENGTH);
		}
		rw_harvest_schedule_prune(root);
		if ((rw_harvest_nkeys & (rw_harvest_nkeys - 1u)) == 0) {
			rw_print("prewarm harvest: %u pipelines recorded\n", rw_harvest_nkeys);
		}
	}
done:
	pthread_mutex_unlock(&rw_harvest_lock);
}

/* Yield while foreground compile or frame commit is active; returns false on stop. */
static bool
rw_prewarm_yield_if_busy(const char *root)
{
	for (unsigned waited_ms = 0; waited_ms < 500u; waited_ms += 2u) {
		if (__atomic_load_n(&rw_prewarm_stopping, __ATOMIC_ACQUIRE) != 0 ||
		    rw_prewarm_stop_file_present(root)) {
			return false;
		}
		if (!rw_prewarm_fg_busy()) {
			return true;
		}
		usleep(2000);
	}
	return __atomic_load_n(&rw_prewarm_stopping, __ATOMIC_ACQUIRE) == 0 &&
	    !rw_prewarm_stop_file_present(root);
}

/* Clean exit gate: stop prewarm and wait briefly for any in-flight compile to unlink current. */
static void
rw_prewarm_shutdown(void)
{
	__atomic_store_n(&rw_prewarm_stopping, 1, __ATOMIC_RELEASE);
	pthread_mutex_lock(&rw_prewarm_exit_lock);
	if (rw_prewarm_in_compile) {
		struct timespec ts;
		if (clock_gettime(CLOCK_REALTIME, &ts) == 0) {
			ts.tv_nsec += 500000000L;
			if (ts.tv_nsec >= 1000000000L) {
				ts.tv_sec += 1;
				ts.tv_nsec -= 1000000000L;
			}
			while (rw_prewarm_in_compile) {
				if (pthread_cond_timedwait(&rw_prewarm_exit_cond,
				    &rw_prewarm_exit_lock, &ts) != 0) {
					break;
				}
			}
		}
	}
	pthread_mutex_unlock(&rw_prewarm_exit_lock);
}

struct rw_prewarm_job {
	id device_object;
	struct rwa_device *device;
};

static void *
rw_prewarm_thread(void *arg)
{
	struct rw_prewarm_job *job = arg;
	const char *root = rw_prewarm_root_dir();
	char prog[RW_PREWARM_PROG_MAX];
	char air_id[RW_PREWARM_ID_MAX], drv_id[RW_PREWARM_ID_MAX];
	uint64_t began = mach_absolute_time();

	pthread_set_qos_class_self_np(QOS_CLASS_BACKGROUND, 0);
	rw_prewarm_sanitize_prog(getprogname(), prog);
	rw_prewarm_copy_identity(air_id, drv_id);

	if (!rw_prewarm_ensure_dirs(root, prog)) {
		goto out;
	}
	(void)rw_prewarm_sync_cache_key(root, air_id, drv_id);
	rw_prewarm_remove_legacy_harvest(root, prog);

	struct rw_prewarm_quarantine q;
	enum rw_prewarm_recover_status rstat = rw_prewarm_recover(root, prog, air_id, &q);
	if (rstat == RW_RECOVER_FAILED) {
		rw_print("prewarm: crash quarantine recovery failed; skipping prewarm for safety\n");
		rw_prewarm_write_progress(root, prog, "stopped", 0, 0, 0, 0);
		rw_prewarm_quarantine_free(&q);
		goto out;
	}
	if (rstat == RW_RECOVER_QUARANTINED) {
		rw_print("prewarm: isolated previous crash (%zu entries, %zu suspect blobs, "
			 "%zu quarantined libraries)\n",
			 q.entries.count, q.suspects.count, q.libraries.count);
	}

	struct rw_prewarm_dir_entry *list = NULL;
	size_t total = rw_prewarm_list_entries(root, prog, &list);
	if (total == 0) {
		rw_prewarm_write_progress(root, prog, "idle", 0, 0, 0,
		    (unsigned)q.entries.count);
		rw_request_prune(false);
		rw_prewarm_quarantine_free(&q);
		goto out;
	}

	unsigned replayed = 0, cached = 0, theirs = 0, failed = 0, bad = 0, quarantined = 0;
	bool stopped = false;
	rw_prewarm_write_progress(root, prog, "running", 0, (unsigned)total, 0,
	    (unsigned)q.entries.count);

	for (size_t idx = 0; idx < total; idx++) {
		if (!rw_prewarm_yield_if_busy(root)) {
			stopped = true;
			break;
		}
		char fpath[PATH_MAX];
		if (snprintf(fpath, sizeof(fpath), "%s/entries/%s/%s", root, prog,
		    list[idx].key_hex) >= (int)sizeof(fpath)) {
			bad++;
			continue;
		}
		uint8_t *ebuf = NULL;
		size_t elen = 0;
		if (!rw_prewarm_read_file(fpath, RW_PREWARM_MAX_ENTRY, &ebuf, &elen)) {
			bad++;
			continue;
		}
		struct rw_prewarm_entry e;
		if (!rw_prewarm_entry_parse_meta(ebuf, elen,
		    (uint32_t)sizeof(struct rwa_render_shape), &e)) {
			free(ebuf);
			bad++;
			continue;
		}
		free(ebuf);

		struct rw_prewarm_digest_list entry_blobs = { 0 };
		if (!rw_prewarm_entry_collect_blobs(&e, &entry_blobs)) {
			rw_prewarm_entry_free(&e);
			bad++;
			continue;
		}
		if (rw_prewarm_quarantine_blocks(&q, e.key, &entry_blobs)) {
			quarantined++;
			(void)unlink(fpath);
			rw_prewarm_dlist_free(&entry_blobs);
			rw_prewarm_entry_free(&e);
			continue;
		}
		/* A resident pipeline needs no replay. Only a miss consumes the disk
		 * payload, which must still pass the blob and pipeline key checks. */
		struct rwa_stitch_node *sn_bufs[RW_LINKED_MAX] = { NULL };
		if (rw_pipe_present(job->device, e.key)) {
			cached++;
			goto next_entry;
		}
		if (!rw_prewarm_entry_load_blobs(root, &e)) {
			bad++;
			goto next_entry;
		}

		struct rwa_render_shape shape;
		memcpy(&shape, e.shape, sizeof(shape));
		struct rwa_linked_function linked[RW_LINKED_MAX];
		bool conv_ok = (e.num_linked <= RW_LINKED_MAX);
		for (unsigned i = 0; conv_ok && i < e.num_linked; i++) {
			linked[i].name = e.linked[i].name;
			linked[i].output = e.linked[i].output;
			linked[i].num_nodes = e.linked[i].num_nodes;
			sn_bufs[i] = calloc(e.linked[i].num_nodes, sizeof(*sn_bufs[i]));
			if (sn_bufs[i] == NULL) {
				conv_ok = false;
				break;
			}
			for (unsigned j = 0; j < e.linked[i].num_nodes; j++) {
				const struct rw_prewarm_node_out *no = &e.linked[i].nodes[j];
				sn_bufs[i][j].function = no->function;
				sn_bufs[i][j].args = no->args;
				sn_bufs[i][j].num_args = no->num_args;
				sn_bufs[i][j].after = no->after;
				sn_bufs[i][j].num_after = no->num_after;
				sn_bufs[i][j].bitcode = no->bitcode;
				sn_bufs[i][j].size = no->bitcode_size;
			}
			linked[i].nodes = sn_bufs[i];
		}

		unsigned char key[CC_SHA256_DIGEST_LENGTH];
		if (!conv_ok) {
			bad++;
			goto next_entry;
		}
		rw_pipe_key_bytes(key, e.vair, e.vair_len, e.vname,
				  e.fair, e.fair_len, e.fname,
				  &shape, e.num_linked != 0 ? linked : NULL, e.num_linked);
		if (memcmp(key, e.key, sizeof(key)) != 0) {
			bad++;
			goto next_entry;
		}
		/* The foreground may have populated the cache during I/O. */
		if (rw_pipe_present(job->device, key)) {
			cached++;
			goto next_entry;
		}
		if (!rw_pipe_inflight_enter(job->device, key)) {
			theirs++;
			goto next_entry;
		}

		/* Clean-exit gate + fail-closed sentinel write before invoking the compiler. */
		pthread_mutex_lock(&rw_prewarm_exit_lock);
		if (__atomic_load_n(&rw_prewarm_stopping, __ATOMIC_ACQUIRE) != 0) {
			pthread_mutex_unlock(&rw_prewarm_exit_lock);
			rw_pipe_inflight_leave(job->device, key);
			stopped = true;
			goto next_entry;
		}
		if (!rw_prewarm_sentinel_write(root, prog, air_id, key, &entry_blobs)) {
			pthread_mutex_unlock(&rw_prewarm_exit_lock);
			rw_pipe_inflight_leave(job->device, key);
			rw_print("prewarm: cannot write crash sentinel; stopping prewarm\n");
			stopped = true;
			goto next_entry;
		}
		rw_prewarm_in_compile = true;
		pthread_mutex_unlock(&rw_prewarm_exit_lock);

		{
			struct rwa_render_info info = { 0 };
			char why[256] = { 0 };
			struct rwa_render *render = NULL;
			const void *vair = e.vair_len != 0 ? e.vair : NULL;
			const void *fair = e.fair_len != 0 ? e.fair : NULL;

			if (e.num_linked != 0 && mesa.render_create_linked == NULL) {
				snprintf(why, sizeof(why),
				    "the compiler library has no linked creation");
			} else {
				render = mesa.render_create_linked != NULL
				    ? mesa.render_create_linked(job->device, vair, e.vair_len,
					  e.vname, fair, e.fair_len, e.fname,
					  linked, e.num_linked, &shape, &info, why, sizeof(why))
				    : mesa.render_create(job->device, vair, e.vair_len, e.vname,
					  fair, e.fair_len, e.fname, &shape, &info,
					  why, sizeof(why));
			}
			if (render != NULL) {
				rw_pipe_keep(job->device, key, render, &info);
			}
			rw_pipe_inflight_leave(job->device, key);

			pthread_mutex_lock(&rw_prewarm_exit_lock);
			bool cleared = rw_prewarm_sentinel_clear(root, prog);
			rw_prewarm_in_compile = false;
			pthread_cond_broadcast(&rw_prewarm_exit_cond);
			pthread_mutex_unlock(&rw_prewarm_exit_lock);

			if (render != NULL) {
				rw_pipe_release(render);
				replayed++;
			} else {
				failed++;
				if (failed <= 4u) {
					rw_print("prewarm: a replayed pipeline is refused: %s\n",
					    why);
				}
			}
			if (!cleared) {
				rw_print("prewarm: cannot clear crash sentinel; stopping prewarm\n");
				stopped = true;
			}
		}

next_entry:
		for (unsigned i = 0; i < e.num_linked && i < RW_LINKED_MAX; i++) {
			free(sn_bufs[i]);
		}
		rw_prewarm_dlist_free(&entry_blobs);
		rw_prewarm_entry_free(&e);
		if (stopped) {
			break;
		}
		if (((idx + 1u) & 15u) == 0) {
			rw_prewarm_write_progress(root, prog, "running",
			    replayed + cached + theirs, (unsigned)total, failed + bad,
			    (unsigned)q.entries.count + quarantined);
		}
	}

	rw_prewarm_write_progress(root, prog, stopped ? "stopped" : "done",
	    replayed + cached + theirs, (unsigned)total, failed + bad,
	    (unsigned)q.entries.count + quarantined);
	if (!stopped) {
		rw_request_prune(false);
	}
	{
		struct mach_timebase_info tb;
		uint64_t ms;

		mach_timebase_info(&tb);
		ms = (mach_absolute_time() - began) * tb.numer / tb.denom / 1000000;
		rw_print("prewarm: %u replayed, %u cached, %u theirs, %u refused, %u bad, "
			 "%u quarantined of %zu (%s) in %llu ms\n",
			 replayed, cached, theirs, failed, bad, quarantined, total,
			 stopped ? "stopped" : "done", (unsigned long long)ms);
	}
	free(list);
	rw_prewarm_quarantine_free(&q);
out:
	[job->device_object release];
	free(job);
	return NULL;
}

/* Harvest-only launches still enqueue maintenance. Arm the stop gate
 * for them too; exit never waits on a cache sweep or starts a new one. */
static bool
rw_prewarm_begin(void)
{
	static bool started;
	bool replay = getenv("ANNIBALE_PREWARM_OFF") == NULL;

	if (!replay && getenv("ANNIBALE_HARVEST_OFF") != NULL) {
		return false;
	}
	pthread_mutex_lock(&rw_harvest_lock);
	if (started) {
		pthread_mutex_unlock(&rw_harvest_lock);
		return false;
	}
	started = true;
	if (atexit(rw_prewarm_shutdown) != 0) {
		__atomic_store_n(&rw_prewarm_stopping, 1, __ATOMIC_RELEASE);
		replay = false;
	}
	pthread_mutex_unlock(&rw_harvest_lock);
	return replay;
}

static void
rw_prewarm_start(AnnibaleMetalDevice *device_object, struct rwa_device *device)
{
	if (!rw_prewarm_begin()) {
		return;
	}
	struct rw_prewarm_job *job = calloc(1, sizeof(*job));
	pthread_t thread;

	if (job == NULL) {
		return;
	}
	job->device_object = [device_object retain];
	job->device = device;
	if (pthread_create(&thread, NULL, rw_prewarm_thread, job) != 0) {
		[job->device_object release];
		free(job);
		return;
	}
	pthread_detach(thread);
}
