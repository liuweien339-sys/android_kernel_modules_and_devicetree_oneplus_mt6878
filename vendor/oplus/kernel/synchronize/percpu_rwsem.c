#include <linux/sched/cputime.h>
#include <linux/sched.h>
#include <linux/sched/rt.h>
#include <linux/list.h>
#include <../kernel/sched/sched.h>
#include <trace/hooks/dtask.h>
#include <linux/rwsem.h>
#include <linux/percpu.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#if IS_ENABLED(CONFIG_OPLUS_FEATURE_SCHED_ASSIST)
#include <../kernel/oplus_cpu/sched/sched_assist/sa_common.h>
#endif

#include "locking_main.h"
#include "percpu_rwsem.h"

static atomic64_t priority_reader_bypass_count = ATOMIC64_INIT(0);
static atomic64_t priority_reader_blocked_count = ATOMIC64_INIT(0);
static atomic64_t priority_reader_timeout_count = ATOMIC64_INIT(0);

extern struct proc_dir_entry *d_oplus_locking;

static int percpu_rwsem_stats_show(struct seq_file *m, void *v)
{
    u64 bypass_count = atomic64_read(&priority_reader_bypass_count);
    u64 blocked_count = atomic64_read(&priority_reader_blocked_count);
    u64 timeout_count = atomic64_read(&priority_reader_timeout_count);
    u64 total_attempts = bypass_count + blocked_count + timeout_count;
    int bypass_rate = total_attempts ? (bypass_count * 100) / total_attempts : 0;

    seq_printf(m, "Percpu-RWSEM Priority Reader Statistics\n");
    seq_printf(m, "======================================\n");
    seq_printf(m, "Feature Status: %s\n",
               locking_opt_enable(LK_PCPU_RWSEM_RT_ENABLE) ? "Enabled" : "Disabled");
    seq_printf(m, "\n");

    seq_printf(m, "Priority Reader Bypass Count:  %llu\n", bypass_count);
    seq_printf(m, "Priority Reader Blocked Count: %llu\n", blocked_count);
    seq_printf(m, "Priority Reader Timeout Count: %llu\n", timeout_count);
    seq_printf(m, "Total Priority Attempts:       %llu\n", total_attempts);
    seq_printf(m, "Bypass Success Rate:           %d%%\n", bypass_rate);
    seq_printf(m, "\n");

    if (total_attempts > 0) {
        seq_printf(m, "Performance Analysis:\n");
        seq_printf(m, "  - Priority tasks attempted lock: %llu times\n", total_attempts);
        seq_printf(m, "  - Successful bypasses: %llu times (reduced latency)\n", bypass_count);
        seq_printf(m, "  - Blocked priority tasks: %llu times (writer active)\n", blocked_count);
        seq_printf(m, "  - Timeout blocked priority tasks: %llu times\n", timeout_count);
        seq_printf(m, "  - Overall effectiveness: %d%% of priority tasks benefited\n", bypass_rate);
    }

    seq_printf(m, "\nLast Updated: %lu jiffies\n", jiffies);

    return 0;
}

static int percpu_rwsem_stats_open(struct inode *inode, struct file *file)
{
    return single_open(file, percpu_rwsem_stats_show, NULL);
}

static const struct proc_ops percpu_rwsem_stats_proc_ops = {
    .proc_open = percpu_rwsem_stats_open,
    .proc_read = seq_read,
    .proc_lseek = seq_lseek,
    .proc_release = single_release,
};

static int create_percpu_rwsem_proc_entry(void)
{
    struct proc_dir_entry *entry;

    if (!d_oplus_locking) {
        pr_err("d_oplus_locking directory not created yet\n");
        return -ENOENT;
    }

    entry = proc_create("percpu_rwsem_stats", 0444, d_oplus_locking, &percpu_rwsem_stats_proc_ops);
    if (!entry) {
        pr_err("Failed to create percpu_rwsem_stats proc entry\n");
        return -ENOMEM;
    }

    pr_info("Percpu-RWSEM stats proc entry created: /proc/oplus_locking/percpu_rwsem_stats\n");
    return 0;
}

static void remove_percpu_rwsem_proc_entry(void)
{
    if (d_oplus_locking) {
        remove_proc_entry("percpu_rwsem_stats", d_oplus_locking);
        pr_info("Percpu-RWSEM stats proc entry removed\n");
    }
}

static inline bool pcpu_rwsem_oemdata_timeout_expired(struct percpu_rw_semaphore *sem)
{
    unsigned long jiffies_threshold = pcpu_rwsem_oemdata_get_jiffies(sem);
    unsigned long jiffies_now = jiffies & PCPU_RWSEM_TIMEOUT_JIFFIES_MASK;

    /*
    reader entered slowpath, however writer hasn't set jiffies yet.
    so we allow it to bypass now.
    */
    if (unlikely(!jiffies_threshold))
        return false;

    if (jiffies_now >= jiffies_threshold)
        return true;

    /*
    62 bit jiffies overflow may happen, so we don't allow bypass.
     */
    if (unlikely(jiffies_threshold - jiffies_now > TIMEOUT_NORMAL))
        return true;

    return false;
}

static bool is_priority_reader(struct percpu_rw_semaphore *sem)
{
    if (!rt_task(current) && !test_task_ux(current))
        return false;

    if (pcpu_rwsem_oemdata_timeout_expired(sem)) {
        atomic64_inc(&priority_reader_timeout_count);
        return false;
    }

    return true;
}

static inline bool check_reader_can_bypass(struct percpu_rw_semaphore *sem)
{
    return pcpu_rwsem_oemdata_get_state(sem) == PCPU_RWSEM_WRITER_NOT_OWNED;
}

static bool rt_reader_bypass_handler(struct percpu_rw_semaphore *sem, bool *ret)
{
    this_cpu_inc(*sem->read_count);

    smp_mb();

    if (!check_reader_can_bypass(sem)) {
        this_cpu_dec(*sem->read_count);
        rcuwait_wake_up(&sem->writer);
        return false;
    }

    *ret = true;
    return true;
}

static bool oplus_readers_active_check(struct percpu_rw_semaphore *sem)
{
    pcpu_rwsem_oemdata_set_state(sem, PCPU_RWSEM_WRITER_ATTEMPTING);
    smp_mb();

    if (per_cpu_sum(*sem->read_count) != 0) {
        pcpu_rwsem_oemdata_set_state(sem, PCPU_RWSEM_WRITER_NOT_OWNED);
        return false;
    }

    pcpu_rwsem_oemdata_set_state(sem, PCPU_RWSEM_WRITER_OWNED);
    return true;
}

static void android_vh_percpu_rwsem_down_read_handler(void *unused,
                                                     struct percpu_rw_semaphore *sem,
                                                     bool try, bool *ret)
{
    if (!locking_opt_enable(LK_PCPU_RWSEM_RT_ENABLE))
        return;

    if (*ret)
        return;

    if (is_priority_reader(sem)) {
        if (rt_reader_bypass_handler(sem, ret))
            atomic64_inc(&priority_reader_bypass_count);
        else if (!*ret)
            atomic64_inc(&priority_reader_blocked_count);
    }
}

static void android_vh_percpu_rwsem_up_write_handler(void *unused, struct percpu_rw_semaphore *sem)
{
    pcpu_rwsem_oemdata_pack(sem, PCPU_RWSEM_WRITER_NOT_OWNED, PCPU_RWSEM_RESET_JIFFIES);

    smp_mb();
}

static unsigned long pcpu_rwsem_blocked_writer_timeout(struct percpu_rw_semaphore *sem,
                                                              unsigned long jiffies_now)
{
    struct task_struct *writer;
    unsigned long timeout = TIMEOUT_NORMAL;

    rcu_read_lock();
    writer = rcu_dereference(sem->writer.task);
    if (writer && rt_task(writer))
        timeout = TIMEOUT_RT;
    else if (writer && test_task_ux(writer))
        timeout = TIMEOUT_UX;
    rcu_read_unlock();

    return jiffies_now + timeout;
}

static void android_rvh_percpu_rwsem_wait_complete_handler(void *unused,
                                                          struct percpu_rw_semaphore *sem,
                                                          long state, bool *complete)
{
    unsigned long timeout_jiffies;

    if (!locking_opt_enable(LK_PCPU_RWSEM_RT_ENABLE))
        return;

    if (*complete)
        return;

    timeout_jiffies = pcpu_rwsem_blocked_writer_timeout(sem, jiffies) &
        PCPU_RWSEM_TIMEOUT_JIFFIES_MASK;
    pcpu_rwsem_oemdata_set_jiffies(sem, timeout_jiffies);
    rcuwait_wait_event(&sem->writer, oplus_readers_active_check(sem), TASK_UNINTERRUPTIBLE);
    *complete = true;
}

void register_percpu_rwsem_vendor_hooks(void)
{
    register_trace_android_vh_percpu_rwsem_down_read(android_vh_percpu_rwsem_down_read_handler, NULL);
    register_trace_android_vh_percpu_rwsem_up_write(android_vh_percpu_rwsem_up_write_handler, NULL);
    register_trace_android_rvh_percpu_rwsem_wait_complete(android_rvh_percpu_rwsem_wait_complete_handler, NULL);

    pr_info("percpu_rwsem vendor hooks registered with RT reader priority support\n");

    if (create_percpu_rwsem_proc_entry())
        pr_err("Failed to create percpu_rwsem proc entry, but hooks registered\n");
}

void unregister_percpu_rwsem_vendor_hooks(void)
{
    unregister_trace_android_vh_percpu_rwsem_down_read(android_vh_percpu_rwsem_down_read_handler, NULL);
    unregister_trace_android_vh_percpu_rwsem_up_write(android_vh_percpu_rwsem_up_write_handler, NULL);

    remove_percpu_rwsem_proc_entry();
}
