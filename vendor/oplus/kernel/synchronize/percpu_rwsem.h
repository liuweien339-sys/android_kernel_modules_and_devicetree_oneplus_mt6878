// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2020-2022 Oplus. All rights reserved.
 */

#ifndef __OPLUS_PERCPU_RWSEM_H__
#define __OPLUS_PERCPU_RWSEM_H__

#include <linux/percpu-rwsem.h>

enum pcpu_rwsem_writer_state {
	PCPU_RWSEM_WRITER_NOT_OWNED = 0,
	PCPU_RWSEM_WRITER_OWNED,
	PCPU_RWSEM_WRITER_ATTEMPTING,
};

/*
timeouts are in jiffies
*/
enum JIFFIES_TIMEOUT_THRESHOLD {
	TIMEOUT_NORMAL = 16,
	TIMEOUT_UX = 1,
	TIMEOUT_RT = 0,
};

#define PCPU_RWSEM_WRITER_STATE_BITS		(2UL)
#define PCPU_RWSEM_WRITER_STATE_MASK		((1UL << PCPU_RWSEM_WRITER_STATE_BITS) - 1)
#define PCPU_RWSEM_TIMEOUT_JIFFIES_MASK		(~0UL >> PCPU_RWSEM_WRITER_STATE_BITS)
#define PCPU_RWSEM_RESET_JIFFIES		(0UL)

#define pcpu_rwsem_oemdata_state(data)					\
	((enum pcpu_rwsem_writer_state)((data) & PCPU_RWSEM_WRITER_STATE_MASK))

#define pcpu_rwsem_oemdata_jiffies(data)				\
	(((data) >> PCPU_RWSEM_WRITER_STATE_BITS) & PCPU_RWSEM_TIMEOUT_JIFFIES_MASK)

static inline void pcpu_rwsem_oemdata_pack(struct percpu_rw_semaphore *sem,
					   enum pcpu_rwsem_writer_state state,
					   unsigned long timeout_jiffies)
{
	struct oplus_task_struct *ots = get_oplus_task_struct(current);

	if (!ots)
		return;

	WRITE_ONCE(ots->pcp_timeout_jiffies,
		   ((timeout_jiffies & PCPU_RWSEM_TIMEOUT_JIFFIES_MASK)
			<< PCPU_RWSEM_WRITER_STATE_BITS) |
		   ((unsigned long)state & PCPU_RWSEM_WRITER_STATE_MASK));
}

static inline void pcpu_rwsem_oemdata_set_state(struct percpu_rw_semaphore *sem,
						enum pcpu_rwsem_writer_state state)
{
	struct oplus_task_struct *ots = get_oplus_task_struct(current);

	if (!ots)
		return;

	WRITE_ONCE(ots->pcp_timeout_jiffies,
		   (ots->pcp_timeout_jiffies & ~PCPU_RWSEM_WRITER_STATE_MASK) |
		   ((unsigned long)state & PCPU_RWSEM_WRITER_STATE_MASK));
}

static inline void pcpu_rwsem_oemdata_set_jiffies(struct percpu_rw_semaphore *sem,
						  unsigned long timeout_jiffies)
{
	struct oplus_task_struct *ots = get_oplus_task_struct(current);

	if (!ots)
		return;

	WRITE_ONCE(ots->pcp_timeout_jiffies,
		   (ots->pcp_timeout_jiffies & PCPU_RWSEM_WRITER_STATE_MASK) |
		   ((timeout_jiffies & PCPU_RWSEM_TIMEOUT_JIFFIES_MASK)
			<< PCPU_RWSEM_WRITER_STATE_BITS));
}

static inline enum pcpu_rwsem_writer_state
pcpu_rwsem_oemdata_get_state(struct percpu_rw_semaphore *sem)
{
	struct task_struct *p;
	struct oplus_task_struct *ots;
	enum pcpu_rwsem_writer_state state = PCPU_RWSEM_WRITER_OWNED;

	rcu_read_lock();
	p = rcu_dereference(sem->writer.task);
	if (p) {
		ots = get_oplus_task_struct(p);
		if (ots)
			state = pcpu_rwsem_oemdata_state(READ_ONCE(ots->pcp_timeout_jiffies));
	}
	rcu_read_unlock();

	return state;
}

static inline unsigned long
pcpu_rwsem_oemdata_get_jiffies(struct percpu_rw_semaphore *sem)
{
	struct task_struct *p;
	struct oplus_task_struct *ots;
	unsigned long timeout_jiffies = 0;

	rcu_read_lock();
	p = rcu_dereference(sem->writer.task);
	if (p) {
		ots = get_oplus_task_struct(p);
		if (ots)
			timeout_jiffies = pcpu_rwsem_oemdata_jiffies(READ_ONCE(ots->pcp_timeout_jiffies));
	}
	rcu_read_unlock();

	return timeout_jiffies;
}

#define per_cpu_sum(var)						\
({									\
    typeof(var) __sum = 0;						\
    int cpu;							\
    compiletime_assert_atomic_type(__sum);				\
    for_each_possible_cpu(cpu)					\
        __sum += per_cpu(var, cpu);				\
    __sum;								\
})


#endif /* __OPLUS_PERCPU_RWSEM_H__ */
