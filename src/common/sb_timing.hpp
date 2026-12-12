#ifndef SB_TIMING_H
#define SB_TIMING_H
#include <stdint.h>
#include <stdio.h>

/* Per-task timing record. Response time is measured from the INTENDED
 * release (timer expiry / interrupt instant), so release latency and jitter
 * are included -- this is what a deadline actually constrains. */
#define SB_JOBS_MAX 2048
typedef struct { int64_t release, start, end, cpu; } sb_job;

typedef struct {
    const char *name;
    int priority;
    double period_ms, deadline_ms, budget_ms;
    unsigned n, misses, over_budget;
    double r_max_ms, r_sum_ms, jitter_max_ms, cpu_max_ms;
    sb_job *jobs;          /* preallocated: no malloc / file I/O in RT path */
    unsigned jobs_used;
} sb_task_stats;

void sb_task_init(sb_task_stats *s, const char *name, int prio,
                  double period_ms, double deadline_ms, double budget_ms);
/* returns 1 if the deadline was missed */
int  sb_task_job(sb_task_stats *s, int64_t release, int64_t start, int64_t end, int64_t cpu_us);
void sb_task_print(const sb_task_stats *s, const char *mode);
void sb_task_csv(const sb_task_stats *s, FILE *f, const char *mode);
void sb_task_free(sb_task_stats *s);

#endif
