#!/usr/bin/env python3
"""Host ASan+UBSan tests for /dev/annibale-jpeg (annibale_jpeg_dev.inc)."""
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
INC_DIR = ROOT / "xnu/files/bsd"
DEV_DIR = ROOT / "xnu/files/bsd/dev/annibale"

C_HARNESS = r'''
#define ANNIBALE_JPEG_HOST_TEST 1

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioccom.h>
#include <sys/types.h>
#include <time.h>

struct proc { int uid; };

#define PZERO     0
#define PCATCH    0x100

static bool g_has_apple_jpeg = false;
static uint32_t g_boot_apple_jpeg = 0u;
static bool g_has_boot_defaults = false;
static uint32_t g_boot_defaults = 1u;
static int PE_parse_boot_argn(const char *name, void *arg, int size) {
	if (strcmp(name, "apple_jpeg") == 0 && size == (int)sizeof(uint32_t)) {
		if (!g_has_apple_jpeg) {
			return 0;
		}
		*(uint32_t *)arg = g_boot_apple_jpeg;
		return 1;
	}
	if (strcmp(name, "boot_defaults") == 0 && size == (int)sizeof(uint32_t)) {
		if (!g_has_boot_defaults) {
			return 0;
		}
		*(uint32_t *)arg = g_boot_defaults;
		return 1;
	}
	return 0;
}

static int annibale_jpeg_test_suser(struct proc *p) {
	return (p != NULL && p->uid == 0) ? 0 : EPERM;
}

typedef int lck_grp_t;
typedef pthread_mutex_t lck_mtx_t;
#define LCK_GRP_DECLARE(name, grp) lck_grp_t name = 0
#define LCK_MTX_DECLARE(name, grp) lck_mtx_t name = PTHREAD_MUTEX_INITIALIZER
static void lck_mtx_lock(lck_mtx_t *m) { assert(pthread_mutex_lock(m) == 0); }
static void lck_mtx_unlock(lck_mtx_t *m) { assert(pthread_mutex_unlock(m) == 0); }

static pthread_cond_t g_cv = PTHREAD_COND_INITIALIZER;

static int msleep(void *chan __unused, lck_mtx_t *mtx, int pri __unused,
    const char *wmesg __unused, struct timespec *ts)
{
	if (ts == NULL) {
		return pthread_cond_wait(&g_cv, mtx);
	}
	struct timespec now, abs_ts;
	clock_gettime(CLOCK_REALTIME, &now);
	abs_ts.tv_sec = now.tv_sec + ts->tv_sec;
	abs_ts.tv_nsec = now.tv_nsec + ts->tv_nsec;
	if (abs_ts.tv_nsec >= 1000000000L) {
		abs_ts.tv_sec += 1;
		abs_ts.tv_nsec -= 1000000000L;
	}
	int rc = pthread_cond_timedwait(&g_cv, mtx, &abs_ts);
	return rc == ETIMEDOUT ? EWOULDBLOCK : rc;
}

static void wakeup(void *chan __unused) { pthread_cond_broadcast(&g_cv); }
static void wakeup_one(void *chan __unused) { pthread_cond_broadcast(&g_cv); }

#include "annibale_jpeg_dev.inc"

struct worker_args {
	int jobs_to_handle;
	int mode; /* 0=normal, 1=nospace, 2=close-midflight, 3=timeout-ignore */
};

static void *worker_thread(void *arg) {
	struct worker_args *wa = (struct worker_args *)arg;
	struct proc root = { .uid = 0 };
	for (int i = 0; i < wa->jobs_to_handle; i++) {
		struct annibale_jpeg_job job;
		int rc = jpeg_dev_ioctl(0, ANNIBALE_JPEG_IOC_WAIT_JOB, (caddr_t)&job, FWRITE, &root);
		assert(rc == 0);
		assert(job.job_id != 0u);
		if (wa->mode == 2) {
			/* Simulate daemon exit while job is in-flight */
			assert(jpeg_dev_close(0, 0, 0, &root) == 0);
			return NULL;
		}
		if (wa->mode == 3) {
			/* Sleep longer than caller timeout, then post stale completion */
			struct timespec sl = { .tv_sec = 0, .tv_nsec = 150000000L };
			nanosleep(&sl, NULL);
			job.io_return = APPLEJPEG_IORET_SUCCESS;
			job.payload.base.encoded_size = 777u;
			assert(jpeg_dev_ioctl(0, ANNIBALE_JPEG_IOC_COMPLETE_JOB, (caddr_t)&job, FWRITE, &root) == 0);
			return NULL;
		}
		if (wa->mode == 1) {
			job.io_return = APPLEJPEG_IORET_NOSPACE;
		} else {
			job.io_return = APPLEJPEG_IORET_SUCCESS;
			if (job.selector != APPLEJPEG_SEL_DECODE && job.selector != APPLEJPEG_SEL_DECODE_V2) {
				job.payload.base.encoded_size = 4321u + job.selector;
			}
		}
		assert(jpeg_dev_ioctl(0, ANNIBALE_JPEG_IOC_COMPLETE_JOB, (caddr_t)&job, FWRITE, &root) == 0);
	}
	return NULL;
}

int main(void) {
	struct proc root = { .uid = 0 };
	struct proc user = { .uid = 501 };
	struct applejpeg_encode_ext ext;
	memset(&ext, 0, sizeof(ext));
	ext.base.src_surface_id = 1u;
	ext.base.src_alloc_size = 4096u;
	ext.base.dst_surface_id = 2u;
	ext.base.dst_alloc_size = 4096u;
	ext.base.width = 64u;
	ext.base.height = 64u;
	ext.base.version = 1u;

	/* 1a. Normal boot (omitted boot-args): C default enables apple_jpeg */
	g_has_boot_defaults = false;
	g_has_apple_jpeg = false;
	jpeg_enabled_probed = false;
	assert(annibale_jpeg_is_enabled());

	/* 1b. Minimal boot (boot_defaults=0, omitted apple_jpeg): disabled */
	g_has_boot_defaults = true;
	g_boot_defaults = 0u;
	g_has_apple_jpeg = false;
	jpeg_enabled_probed = false;
	assert(!annibale_jpeg_is_enabled());
	assert(annibale_jpeg_submit_job(APPLEJPEG_SEL_ENCODE, &ext, APPLEJPEG_PARAMS_SIZE, 100u)
	    == APPLEJPEG_IORET_NOT_READY);

	/* 1c. Minimal boot with explicit opt-in (boot_defaults=0 apple_jpeg=1): enabled */
	g_has_boot_defaults = true;
	g_boot_defaults = 0u;
	g_has_apple_jpeg = true;
	g_boot_apple_jpeg = 1u;
	jpeg_enabled_probed = false;
	assert(annibale_jpeg_is_enabled());

	/* 1d. Explicit opt-out (apple_jpeg=0): disabled and submit returns NOT_READY immediately */
	g_has_boot_defaults = false;
	g_has_apple_jpeg = true;
	g_boot_apple_jpeg = 0u;
	jpeg_enabled_probed = false;
	assert(!annibale_jpeg_is_enabled());
	assert(annibale_jpeg_submit_job(APPLEJPEG_SEL_ENCODE, &ext, APPLEJPEG_PARAMS_SIZE, 100u)
	    == APPLEJPEG_IORET_NOT_READY);

	/* 2. Enable via default normal boot */
	g_has_boot_defaults = false;
	g_has_apple_jpeg = false;
	jpeg_enabled_probed = false;
	assert(annibale_jpeg_is_enabled());

	/* 3. Root-only suser() enforcement */
	assert(jpeg_dev_open(0, FWRITE, 0, &user) == EPERM);
	assert(jpeg_dev_open(0, 0, 0, &user) == EPERM);

	/* 4. No worker connected: immediate NOT_READY, O_RDONLY stats allowed without claiming worker */
	assert(annibale_jpeg_submit_job(APPLEJPEG_SEL_ENCODE, &ext, APPLEJPEG_PARAMS_SIZE, 100u)
	    == APPLEJPEG_IORET_NOT_READY);
	assert(jpeg_dev_open(0, 0, 0, &root) == 0);
	struct annibale_jpeg_stats st;
	assert(jpeg_dev_ioctl(0, ANNIBALE_JPEG_IOC_GET_STATS, (caddr_t)&st, 0, &root) == 0);
	assert(st.worker_connected == 0u);
	struct annibale_jpeg_job ro_job;
	assert(jpeg_dev_ioctl(0, ANNIBALE_JPEG_IOC_WAIT_JOB, (caddr_t)&ro_job, 0, &root) == EPERM);
	assert(jpeg_dev_ioctl(0, ANNIBALE_JPEG_IOC_COMPLETE_JOB, (caddr_t)&ro_job, 0, &root) == EPERM);
	assert(jpeg_dev_close(0, 0, 0, &root) == 0);

	/* 5. Single O_RDWR worker open + duplicate EBUSY + FNONBLOCK EAGAIN */
	assert(jpeg_dev_open(0, FWRITE, 0, &root) == 0);
	assert(jpeg_dev_open(0, FWRITE, 0, &root) == EBUSY);
	assert(jpeg_dev_ioctl(0, ANNIBALE_JPEG_IOC_WAIT_JOB, (caddr_t)&ro_job, FWRITE | FNONBLOCK, &root) == EAGAIN);

	/* 6. End-to-end encode sel3/sel4/sel6, decode sel1/sel7 */
	pthread_t wt;
	struct worker_args wa = { .jobs_to_handle = 5, .mode = 0 };
	assert(pthread_create(&wt, NULL, worker_thread, &wa) == 0);

	assert(annibale_jpeg_submit_job(APPLEJPEG_SEL_ENCODE, &ext, APPLEJPEG_PARAMS_SIZE, 1000u)
	    == APPLEJPEG_IORET_SUCCESS);
	assert(ext.base.encoded_size == 4321u + APPLEJPEG_SEL_ENCODE);

	assert(annibale_jpeg_submit_job(APPLEJPEG_SEL_ENCODE_EXT, &ext, APPLEJPEG_ENCODE_EXT_SIZE, 1000u)
	    == APPLEJPEG_IORET_SUCCESS);
	assert(ext.base.encoded_size == 4321u + APPLEJPEG_SEL_ENCODE_EXT);

	assert(annibale_jpeg_submit_job(APPLEJPEG_SEL_ENCODE_V2, &ext, APPLEJPEG_V2_SIZE, 1000u)
	    == APPLEJPEG_IORET_SUCCESS);
	assert(ext.base.encoded_size == 4321u + APPLEJPEG_SEL_ENCODE_V2);

	assert(annibale_jpeg_submit_job(APPLEJPEG_SEL_DECODE, &ext, APPLEJPEG_PARAMS_SIZE, 1000u)
	    == APPLEJPEG_IORET_SUCCESS);

	assert(annibale_jpeg_submit_job(APPLEJPEG_SEL_DECODE_V2, &ext, APPLEJPEG_V2_SIZE, 1000u)
	    == APPLEJPEG_IORET_SUCCESS);
	assert(pthread_join(wt, NULL) == 0);

	/* 7. NOSPACE propagation and GET_STATS accounting */
	wa.jobs_to_handle = 1;
	wa.mode = 1;
	assert(pthread_create(&wt, NULL, worker_thread, &wa) == 0);
	assert(annibale_jpeg_submit_job(APPLEJPEG_SEL_ENCODE, &ext, APPLEJPEG_PARAMS_SIZE, 1000u)
	    == APPLEJPEG_IORET_NOSPACE);
	assert(pthread_join(wt, NULL) == 0);

	assert(jpeg_dev_ioctl(0, ANNIBALE_JPEG_IOC_GET_STATS, (caddr_t)&st, 0, &root) == 0);
	assert(st.worker_connected == 1u);
	assert(st.encode_ok == 3u);
	assert(st.encode_nospace == 1u);
	assert(st.decode_ok == 2u);
	assert(st.timeouts == 0u);

	/* 8. Caller timeout + stale COMPLETE_JOB harmlessly ignored */
	wa.jobs_to_handle = 1;
	wa.mode = 3;
	assert(pthread_create(&wt, NULL, worker_thread, &wa) == 0);
	assert(annibale_jpeg_submit_job(APPLEJPEG_SEL_ENCODE, &ext, APPLEJPEG_PARAMS_SIZE, 40u)
	    == APPLEJPEG_IORET_NOT_READY);
	assert(pthread_join(wt, NULL) == 0);
	assert(jpeg_dev_ioctl(0, ANNIBALE_JPEG_IOC_GET_STATS, (caddr_t)&st, 0, &root) == 0);
	assert(st.timeouts == 1u);
	assert(st.encode_ok == 3u); /* stale completion did not increment encode_ok */

	/* 9. Worker close() wakes in-flight caller immediately with NOT_READY */
	wa.jobs_to_handle = 1;
	wa.mode = 2;
	assert(pthread_create(&wt, NULL, worker_thread, &wa) == 0);
	assert(annibale_jpeg_submit_job(APPLEJPEG_SEL_ENCODE, &ext, APPLEJPEG_PARAMS_SIZE, 1000u)
	    == APPLEJPEG_IORET_NOT_READY);
	assert(pthread_join(wt, NULL) == 0);
	assert(jpeg_dev_ioctl(0, ANNIBALE_JPEG_IOC_GET_STATS, (caddr_t)&st, 0, &root) == 0);
	assert(st.worker_connected == 0u);

	/* 10. Invalid args / unsupported selector rejected fail-closed */
	assert(annibale_jpeg_submit_job(APPLEJPEG_SEL_ENCODE, &ext, 16u, 100u) == APPLEJPEG_IORET_BAD_ARG);
	assert(annibale_jpeg_submit_job(99u, &ext, APPLEJPEG_PARAMS_SIZE, 100u) == APPLEJPEG_IORET_UNSUPPORTED);
	assert(jpeg_dev_ioctl(0, 0x12345678UL, (caddr_t)&st, 0, &root) == ENOTTY);

	printf("PASS: /dev/annibale-jpeg bridge verified (10/10 cases)\n");
	return 0;
}
'''


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="annibale-jpeg-dev-") as td:
        src = Path(td) / "test_jpeg_dev.c"
        exe = Path(td) / "test_jpeg_dev"
        src.write_text(C_HARNESS, encoding="utf-8")
        cmd = [
            "clang",
            "-std=c11",
            "-O1",
            "-g",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wshadow",
            "-fsanitize=address,undefined",
            f"-I{INC_DIR}",
            f"-I{DEV_DIR}",
            str(src),
            "-pthread",
            "-o",
            str(exe),
        ]
        subprocess.run(cmd, check=True)
        subprocess.run([str(exe)], check=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
