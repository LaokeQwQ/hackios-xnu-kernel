#!/usr/bin/env python3
"""Run the Wi-Fi worker and enqueue paths with a condition variable and no polling."""
from pathlib import Path
import subprocess
import tempfile


source = (Path(__file__).resolve().parents[2] / 'wifi/lx/src/lx_base.c').read_text()
worker = source[source.index('struct lx_workqueue {'):
                source.index('struct workqueue_struct *\nlinux_create_workqueue_common')]
dispatch = source[source.index('static bool\nwork_can_queue_locked('):
                  source.index('#include "lx_work_cancel.inc"')]

model = r'''
#include <assert.h>
#include <pthread.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>

#define __containerof(p, t, f) ((t *)((char *)(p) - offsetof(t, f)))
#define nitems(x) (sizeof(x) / sizeof((x)[0]))
#define atomic_set(p, v) (*(p) = (v))
#define atomic_read(p) (*(p))
#define SLICE_NS 5000000
enum { WORK_IDLE, WORK_QUEUED };
struct workqueue_struct { int pad; };
struct work_struct {
    void (*func)(struct work_struct *);
    unsigned state;
    struct workqueue_struct *work_queue;
};

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t ready = PTHREAD_COND_INITIALIZER, drained = PTHREAD_COND_INITIALIZER;
static void *lx_os_thread_self(void) { return (void *)pthread_self(); }
static void lx_os_lock(void) { pthread_mutex_lock(&lock); }
static void lx_os_unlock(void) { pthread_mutex_unlock(&lock); }
static void lx_os_sleep(void *, unsigned long long);
static void lx_os_wakeup(void *);
static void lx_clock_read(void) { }
'''

cases = r'''
static struct lx_workqueue q;
static unsigned calls;

static void lx_os_sleep(void *key, unsigned long long ns)
{
    assert(key == &q && ns == 0);
    pthread_cond_signal(&drained);
    pthread_cond_wait(&ready, &lock);
}

static void lx_os_wakeup(void *key)
{
    if (key == &q) {
        pthread_cond_signal(&ready);
    }
}

static void run(struct work_struct *work)
{
    lx_os_lock();
    if (++calls % 2) {
        assert(work_can_queue_locked(&q.shown, work));
        assert(work_queue_locked(&q.shown, work));
    }
    lx_os_unlock();
}

static void *start(void *p)
{
    worker(p);
    return NULL;
}

int main(void)
{
    pthread_t thread;
    struct work_struct item = { .func = run };
    assert(linux_queue_work_on(0, &q.shown, &item));
    assert(!linux_queue_work_on(0, &q.shown, &item));
    assert(!pthread_create(&thread, NULL, start, &q));
    for (unsigned i = 0; i <= 1000; i++) {
        lx_os_lock();
        while (q.running || q.count) {
            pthread_cond_wait(&drained, &lock);
        }
        assert(calls == 2 * (i + 1));
        lx_os_unlock();
        if (i < 1000) {
            assert(linux_queue_work_on(0, &q.shown, &item));
        }
    }
    puts("Wi-Fi worker: prequeued work, duplicate, requeue and 1000 wakeups passed");
}
'''

with tempfile.TemporaryDirectory() as td:
    binary = Path(td) / 'worker'
    subprocess.run(['cc', '-Wall', '-Werror', '-pthread', '-x', 'c', '-', '-o', binary],
                   input=model + worker + dispatch + cases, text=True, check=True)
    subprocess.run([binary], check=True, timeout=12)
