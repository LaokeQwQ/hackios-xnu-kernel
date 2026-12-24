/*
 * The secure world's wait queues. A call that finds its lock taken is answered SLEEP, with the number of
 * a queue and the call's context: it stays open over there until the queue is woken and RESUME is called
 * with that context. An answer of WAKE wakes a queue and wants an ACK. (The phone's own kernel:
 * drivers/firmware/qcom_scm-smc.c, scm_smc_do_quirk(), and scm_irq_work() in qcom_scm.c.)
 *
 * A call left asleep never ends. AUTH_AND_RESET of the modem's device tree was left so in one of 14 starts of
 * the phone: no modem, and a status bar that searched for a network at 120 frames a second.
 *
 * The wake is announced by an interrupt; GET is asked every millisecond here instead, for the few calls of
 * a start that wait at all. All drivers' calls sleep on the same queue and a wake is told once, to whoever
 * asks, so all of them come here. Included by annibale_ipa.c before annibale_tz_smc().
 */
#define SCM_WAITQ_SLEEP         2
#define SCM_WAITQ_WAKE          3
#define SCM_WAITQ_ACK           SCM_CALL(0x24, 1)
#define SCM_WAITQ_RESUME        SCM_CALL(0x24, 2)
#define SCM_WAITQ_GET           SCM_CALL(0x24, 3)
#define SCM_FAST                (1ULL << 31)
#define SCM_WAITQ_MS            5000

extern bool annibale_scm_waitq(int64_t answer, uint64_t queue, uint64_t *function);

static uint64_t scm_woken[8];           /* a queue that was woken + 1, 0: free */

/* `queue` was woken: for the caller that waits for it, which need not be the one that heard. */
static void
scm_waitq_woken(uint32_t queue)
{
	for (unsigned i = 0; i < sizeof(scm_woken) / sizeof(scm_woken[0]); i++) {
		if (os_atomic_cmpxchg(&scm_woken[i], 0, (uint64_t) queue + 1, seq_cst)) {
			return;
		}
	}
}

/* Ask which queues were woken. False: this firmware does not say. */
static bool
scm_waitq_ask(void)
{
	uint64_t more;

	do {
		register uint64_t x0 __asm__("x0") = SCM_WAITQ_GET | SCM_SIP | SCM_64 | SCM_FAST;
		register uint64_t x1 __asm__("x1") = 0;
		register uint64_t x2 __asm__("x2") = 0;
		register uint64_t x3 __asm__("x3") = 0;

		__asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) :
		    : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		if (x0 != 0) {
			return false;
		}
		more = x3;
		if (x2 == 0) {          /* nobody was woken */
			break;
		}
		scm_waitq_woken((uint32_t) x1);
	} while (more != 0);
	return true;
}

/* Until `queue` is woken. False: it was not in SCM_WAITQ_MS. */
static bool
scm_waitq_wait(uint32_t queue)
{
	for (unsigned ms = 0; ms < SCM_WAITQ_MS && scm_waitq_ask(); ms++) {
		for (unsigned i = 0; i < sizeof(scm_woken) / sizeof(scm_woken[0]); i++) {
			if (os_atomic_cmpxchg(&scm_woken[i], (uint64_t) queue + 1, 0, seq_cst)) {
				printf("annibale-tz: a call slept %u ms on queue %#x\n", ms, queue);
				return true;
			}
		}
		delay_for_interval(1, NSEC_PER_MSEC);
	}
	printf("annibale-tz: a call sleeps on queue %#x and is not woken\n", queue);
	return false;
}

/*
 * For an answer of SLEEP or WAKE with `queue` in x1. True: call on with *function in x0, 1 in x1, the
 * answer's x2 as it is and 0 in the rest. False: another answer, or a queue nobody woke.
 */
bool
annibale_scm_waitq(int64_t answer, uint64_t queue, uint64_t *function)
{
	if (answer == SCM_WAITQ_WAKE) {
		scm_waitq_woken((uint32_t) queue);
		*function = SCM_WAITQ_ACK | SCM_SIP | SCM_64;
		return true;
	}
	if (answer == SCM_WAITQ_SLEEP && scm_waitq_wait((uint32_t) queue)) {
		*function = SCM_WAITQ_RESUME | SCM_SIP | SCM_64;
		return true;
	}
	return false;
}
