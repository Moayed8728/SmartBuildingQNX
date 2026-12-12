#include "sb_timing.hpp"
#include "sb_os.hpp"
#include "sb_config.hpp"
#include <stdlib.h>
#include <string.h>

void sb_task_init(sb_task_stats *s, const char *name, int prio,
                  double period_ms, double deadline_ms, double budget_ms) {
    memset(s, 0, sizeof(*s));
    s->name = name; s->priority = prio;
    s->period_ms = period_ms; s->deadline_ms = deadline_ms; s->budget_ms = budget_ms;
    s->jobs = static_cast<sb_job*>(calloc(SB_JOBS_MAX, sizeof(sb_job)));
}

int sb_task_job(sb_task_stats *s, int64_t release, int64_t start, int64_t end, int64_t cpu_us) {
    const double r = (end - release) / 1000.0;
    const double j = (start - release) / 1000.0;
    const double c = cpu_us >= 0 ? cpu_us / 1000.0 : 0.0;
    s->n++;
    s->r_sum_ms += r;
    if (r > s->r_max_ms) s->r_max_ms = r;
    if (j > s->jitter_max_ms) s->jitter_max_ms = j;
    if (c > s->cpu_max_ms) s->cpu_max_ms = c;
    if (s->budget_ms > 0 && c > s->budget_ms) s->over_budget++;
    int miss = s->deadline_ms > 0 && r > s->deadline_ms;
    if (miss) {
        s->misses++;
        sb_trace(TR_DEADLINE_MISS, "MISS %s r=%.2fms", s->name, r);
    }
    if (s->jobs && s->jobs_used < SB_JOBS_MAX) {
        sb_job *jb = &s->jobs[s->jobs_used++];
        jb->release = release; jb->start = start; jb->end = end; jb->cpu = cpu_us;
    }
    return miss;
}

void sb_task_print(const sb_task_stats *s, const char *mode) {
    char tbuf[24];
    if (s->period_ms > 0) snprintf(tbuf, sizeof(tbuf), "%.0f", s->period_ms);
    else snprintf(tbuf, sizeof(tbuf), "sporadic");
    printf("[TIMING] mode=%s task=%s P=%d T_ms=%s D_ms=%.1f C_budget_ms=%.1f "
           "n=%u C_obs_max_ms=%.3f R_max_ms=%.3f R_avg_ms=%.3f jitter_max_ms=%.3f "
           "misses=%u over_budget=%u\n",
           mode, s->name, s->priority, tbuf, s->deadline_ms, s->budget_ms, s->n,
           s->cpu_max_ms, s->r_max_ms, s->n ? s->r_sum_ms / s->n : 0.0,
           s->jitter_max_ms, s->misses, s->over_budget);
}

void sb_task_csv(const sb_task_stats *s, FILE *f, const char *mode) {
    if (!f || !s->jobs) return;
    for (unsigned i = 0; i < s->jobs_used; i++) {
        const sb_job *j = &s->jobs[i];
        const double r = (j->end - j->release) / 1000.0;
        fprintf(f, "%s,%s,%d,%.1f,%.1f,%u,%lld,%lld,%lld,%lld,%.3f,%d\n",
                mode, s->name, s->priority, s->period_ms, s->deadline_ms, i,
                (long long)j->release, (long long)j->start, (long long)j->end,
                (long long)j->cpu, r, s->deadline_ms > 0 && r > s->deadline_ms);
    }
}

void sb_task_free(sb_task_stats *s) { free(s->jobs); s->jobs = NULL; }
