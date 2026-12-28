/* Model the function-like macros visible through XNU's kern/queue.h.
 * Force-include this before the real USB implementation as well as the
 * test. A call through a member (p->enqueue(...)) is expanded by the
 * preprocessor just like a free function call. Do not undefine the
 * kernel's macro to make USB headers compile.
 */
#ifndef ANNIBALE_USB_QUEUE_KERN_FIXTURE_H
#define ANNIBALE_USB_QUEUE_KERN_FIXTURE_H

struct test_kern_queue {
    void *tail;
};

static inline void
enqueue_tail(struct test_kern_queue *queue, void *elt)
{
    queue->tail = elt;
}

#define enqueue(queue, elt) enqueue_tail(queue, elt)

#endif
