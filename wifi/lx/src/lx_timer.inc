/* Part of lx_base.c: jiffies, timers, and work that waits for its time. */

/*
 * A thousand ticks a second. The clock is read wherever the driver begins to do something (its interrupt thread, a
 * piece of work, a timer), so that the thread that runs the timers sleeps until one is due and not to count.
 */
int hz = 1000;
unsigned long jiffies;

void
lx_clock_read(void)
{
	unsigned long now = (unsigned long)(lx_os_nanoseconds() / 1000000ull);

	if ((long)(now - jiffies) > 0) {
		jiffies = now;
	}
}

uint64_t lkpi_msec2hz_rem = 1, lkpi_msec2hz_div = 1, lkpi_msec2hz_max = 0x7fffffff;

static unsigned long long
ticks_to_ns(unsigned long ticks)
{
	return ((unsigned long long)ticks * 1000000ull);
}

enum { WORK_IDLE = 0, WORK_QUEUED = 2, WORK_DELAYED = 4, WORK_CANCELING = 8 };

static bool work_queue_locked(struct workqueue_struct *, struct work_struct *);
static bool work_can_queue_locked(struct workqueue_struct *, struct work_struct *);

static struct timer_list *armed[16];
static struct {
	struct delayed_work *work;
	unsigned long when;
} later[16];

int lx_radio_state_mode(void);

static void
ticker(void *argument)
{
	for (;;) {
		struct timer_list *due = NULL;
		int mode;
		unsigned long long sleep_ns;
		bool any_pending = false;
		unsigned long earliest = 0;

		lx_os_lock();
		lx_clock_read();
		mode = lx_radio_state_mode();
		for (unsigned i = 0; i < nitems(armed); i++) {
			if (armed[i] != NULL) {
				if (!any_pending || (long)(armed[i]->expires - earliest) < 0) {
					earliest = armed[i]->expires;
					any_pending = true;
				}
			}
		}
		for (unsigned i = 0; i < nitems(later); i++) {
			if (later[i].work != NULL) {
				if (!any_pending || (long)(later[i].when - earliest) < 0) {
					earliest = later[i].when;
					any_pending = true;
				}
			}
		}
		if (mode == 0) {
			if (!any_pending) {
				sleep_ns = 0;
			} else if ((long)(earliest - jiffies) > 0) {
				sleep_ns = (unsigned long long)(earliest - jiffies) * 1000000ull;
			} else {
				sleep_ns = 1 * 1000000ull;
			}
		} else if (mode == 1) {
			sleep_ns = 1000 * 1000000ull; /* associated: until the next timer */
			if (any_pending) {
				long left = (long)(earliest - jiffies);
				unsigned long long delta_ns = (unsigned long long)(left > 0 ? left : 1) * 1000000ull;
				if (delta_ns < sleep_ns) {
					sleep_ns = delta_ns;
				}
			}
		} else {
			sleep_ns = 10 * 1000000ull;
			if (any_pending && (long)(earliest - jiffies) > 0) {
				unsigned long long delta_ns = (unsigned long long)(earliest - jiffies) * 1000000ull;
				if (delta_ns < sleep_ns) {
					sleep_ns = delta_ns;
				}
			}
		}
		lx_os_sleep(&jiffies, sleep_ns);
		lx_clock_read();
		for (unsigned i = 0; i < nitems(armed) && due == NULL; i++) {
			if (armed[i] != NULL && (long)(jiffies - armed[i]->expires) >= 0) {
				due = armed[i];
				armed[i] = NULL;
			}
		}
		for (unsigned i = 0; i < nitems(later); i++) {
			if (later[i].work != NULL && (long)(jiffies - later[i].when) >= 0) {
				struct work_struct *work = &later[i].work->work;

				/* Keep the timer pending if the queue is full. Cancellation sees either stage. */
				if (work_queue_locked(work->work_queue, work)) {
					later[i].work = NULL;
				} else {
					later[i].when = jiffies + 1;
				}
			}
		}
		lx_os_unlock();
		/* (a timer that a part of the driver not built yet would have given its function has none) */
		if (due != NULL && due->function_415 != NULL) {
			due->function_415(due);
		}
	}
}

/* Work that is to be queued when some time has passed: the thread above does that. */
void
linux_init_delayed_work(struct delayed_work *dwork, work_func_t function)
{
	bzero(dwork, sizeof(*dwork));
	INIT_WORK(&dwork->work, function);
}

bool
linux_queue_delayed_work_on(int cpu, struct workqueue_struct *wq, struct delayed_work *dwork, unsigned long delay)
{
	int slot = -1;

	if (delay == 0) {
		return (linux_queue_work_on(cpu, wq, &dwork->work));
	}
	lx_os_lock();
	if (!work_can_queue_locked(wq, &dwork->work)) {
		lx_os_unlock();
		return (false);
	}
	for (unsigned i = 0; i < nitems(later); i++) {
		if (later[i].work == NULL) {
			slot = (int)i;
			break;
		}
	}
	if (slot >= 0) {
		lx_clock_read();
		atomic_set(&dwork->work.state, WORK_DELAYED);
		dwork->work.work_queue = wq;
		later[slot].work = dwork;
		later[slot].when = jiffies + delay;
		lx_os_wakeup(&jiffies);
	}
	lx_os_unlock();
	if (slot < 0) {
		printf("lx: no room for more work that waits for its time: one piece will not be done\n");
	}
	return (slot >= 0);
}

static bool
work_cancel_timer_locked(struct work_struct *work)
{
	for (unsigned i = 0; i < nitems(later); i++) {
		if (later[i].work != NULL && &later[i].work->work == work) {
			later[i].work = NULL;
			atomic_set(&work->state, WORK_IDLE);
			return (true);
		}
	}
	return (false);
}

/* (A timer's function that is running on the ticker's thread at this moment is not waited for.) */
int
timer_delete_sync(struct timer_list *timer)
{
	int was = 0;

	lx_os_lock();
	for (unsigned i = 0; i < nitems(armed); i++) {
		if (armed[i] == timer) {
			armed[i] = NULL;
			was = 1;
		}
	}
	lx_os_unlock();
	return (was);
}

void
lx_pause_ms(unsigned ms)
{
	static char nothing;			/* (an address nobody wakes) */

	lx_os_lock();
	lx_os_sleep(&nothing, ms * 1000000ull);
	lx_os_unlock();
}

void
callout_init(struct callout *c, int mpsafe)
{
	bzero(c, sizeof(*c));
}

int
mod_timer(struct timer_list *timer, unsigned long expires)
{
	int was = 0, slot = -1;

	lx_os_lock();
	for (unsigned i = 0; i < nitems(armed); i++) {
		if (armed[i] == timer) {
			was = 1;
			slot = (int)i;
		} else if (armed[i] == NULL && slot < 0) {
			slot = (int)i;
		}
	}
	timer->expires = expires;
	if (slot >= 0) {
		armed[slot] = timer;
		lx_os_wakeup(&jiffies);
	}
	lx_os_unlock();
	if (slot < 0) {
		printf("lx: no room for another timer: one will not fire\n");
	}
	return (was);
}
