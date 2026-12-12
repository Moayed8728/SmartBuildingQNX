/*
 * SmartBuildingQNX -- one-click launcher for the Momentics "Run" button.
 * Starts the three QNX processes (fork: separate address spaces and PIDs,
 * communicating ONLY through QNX message passing), runs the three
 * concurrency experiments back-to-back and prints a Baseline-vs-Resolution
 * comparison table. Each child's console goes to its own log file so the
 * Momentics console is never interleaved.
 *
 * Usage: SmartBuildingQNX [all|race|inversion|resolved] [seconds 6..60]
 *        SB_VERBOSE=1 prints every log line; SB_NO_PIN=1 disables CPU pinning.
 */
#include "sb_config.hpp"
#include "sb_os.hpp"
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

int edge_main(int argc, char **argv);
int broker_main(int argc, char **argv);
int telemetry_main(int argc, char **argv);

static const char *log_dir(void) { const char *d = getenv("SB_LOG_DIR"); return (d && *d) ? d : "/tmp/sbqnx_logs"; }

static pid_t spawn(const char *mode, const char *proc, int (*fn)(int, char **), int seconds) {
    char path[256], secs[16];
    snprintf(path, sizeof(path), "%s/%s_%s.log", log_dir(), mode, proc);
    snprintf(secs, sizeof(secs), "%d", seconds);
    fflush(stdout);
    pid_t pid = fork();
    if (pid == 0) {
        int fd = open(path, O_CREAT | O_TRUNC | O_WRONLY, 0644);
        if (fd >= 0) { dup2(fd, STDOUT_FILENO); dup2(fd, STDERR_FILENO); close(fd); }
        char *args[] = { (char *)proc, (char *)mode, secs, NULL };
        _exit(fn(3, args));
    }
    return pid;
}

static double res_get(const char *mode, const char *proc, const char *key) {
    char path[256], line[160];
    snprintf(path, sizeof(path), "%s/%s_%s.res", log_dir(), mode, proc);
    FILE *f = fopen(path, "r");
    if (!f) return -1;
    const size_t kl = strlen(key);
    double v = -1;
    while (fgets(line, sizeof(line), f))
        if (!strncmp(line, key, kl) && line[kl] == '=') { v = atof(line + kl + 1); break; }
    fclose(f);
    return v;
}

static void show_log(const char *mode, const char *proc, int verbose) {
    static const char *tags[] = { "[TIMING]", "[CP1]", "[CP2]", "[SAFETY] mode", "[SENSOR] mode",
        "[SECURITY] mode", "[CONTROL_RESULT]", "[CARLI_LAB]", "[EDGE_RESULT]", "[BROKER] SUMMARY", "[BROKER] CLIENT_DRIVEN", "[BROKER] platform",
        "[TELEMETRY] SUMMARY", "[SECURITY_TEST]", "[EDGE] platform", "[EDGE] ctrl", "[BROKER] CLIENT_DISCONNECT",
        "[SAFETY] mode=", "LOST_SAFETY_OVERRIDE", "[WATCHDOG]", "[CONTROLLER] mode", "[OS]", "FAIL", "[TELEMETRY] LINK" };
    static const int cap[] = { 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 9, 1, 1, 99, 1, 1, 2, 3, 2, 3, 2, 3, 9, 1 };
    int used[sizeof(tags) / sizeof(tags[0])] = {0};
    char path[256], line[1024];
    snprintf(path, sizeof(path), "%s/%s_%s.log", log_dir(), mode, proc);
    FILE *f = fopen(path, "r");
    if (!f) return;
    printf("  ---- %s ----\n", proc);
    while (fgets(line, sizeof(line), f)) {
        if (verbose) { fputs(line, stdout); continue; }
        for (unsigned i = 0; i < sizeof(tags) / sizeof(tags[0]); i++)
            if (strstr(line, tags[i])) { if (used[i]++ < cap[i]) fputs(line, stdout); break; }
    }
    fclose(f);
}

static int run_mode(const char *mode, int seconds, int verbose) {
    printf("\n==================================================================\n");
    printf(" SMART BUILDING ENERGY MANAGEMENT (Watari 2024 + Carli 2020) | QNX SIL | mode=%s | %d s\n", mode, seconds);
    printf("==================================================================\n");
    pid_t b = spawn(mode, "broker", broker_main, seconds);
    sb_sleep_ms(400);                                  /* name_attach before name_open */
    pid_t t = spawn(mode, "telemetry", telemetry_main, seconds + 1);
    sb_sleep_ms(300);
    pid_t e = spawn(mode, "edge", edge_main, seconds);
    int st;
    int edge_st=0, telemetry_st=0;
    waitpid(e, &edge_st, 0);
    waitpid(t, &telemetry_st, 0);
    kill(b, SIGTERM);
    waitpid(b, &st, 0);
    show_log(mode, "edge", verbose);
    show_log(mode, "broker", verbose);
    show_log(mode, "telemetry", verbose);
    const int process_ok = WIFEXITED(edge_st) && WEXITSTATUS(edge_st) == 0 &&
                           WIFEXITED(telemetry_st) && WEXITSTATUS(telemetry_st) == 0;
    printf("[PROCESS_CHECK] mode=%s edge_exit=%d telemetry_exit=%d status=%s\n",mode,
           WIFEXITED(edge_st) ? WEXITSTATUS(edge_st) : -1,
           WIFEXITED(telemetry_st) ? WEXITSTATUS(telemetry_st) : -1,
           process_ok ? "PASS" : "CHECK_LOGS");
    return process_ok;
}

int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    const char *which = argc > 1 ? argv[1] : "all";
    const int seconds = argc > 2 ? atoi(argv[2]) : 15;
    if (seconds < 6 || seconds > 60 || (strcmp(which, "all") && sb_parse_mode(which) < 0)) {
        fprintf(stderr, "usage: %s [all|race|inversion|resolved] [6..60 s]\n", argv[0]);
        return 2;
    }
    const char *v = getenv("SB_VERBOSE");
    const int verbose = v && *v == '1';
    mkdir(log_dir(), 0755);
    printf("SmartBuildingQNX | platform=%s | logs=%s\n", sb_platform(), log_dir());
    printf("P1 edge_node (sensor_node M1 + actuator_ctrl/watchdog M2 + optimization controller) | P2 ipc_security_broker (M3) | "
           "P3 telemetry_genai_client (M4)\n");

    const char *modes[3] = { "race", "inversion", "resolved" };
    int ran[3] = {0};
    int process_ok = 1;
    for (int i = 0; i < 3; i++)
        if (!strcmp(which, "all") || !strcmp(which, modes[i])) { process_ok &= run_mode(modes[i], seconds, verbose); ran[i] = 1; }

    printf("\n================ BASELINE vs QNX RESOLUTION (measured) ================\n");
    printf("%-44s", "metric");
    for (int i = 0; i < 3; i++) if (ran[i]) printf("%12s", modes[i]);
    printf("\n");
    struct { const char *label, *proc, *key; const char *fmt; } rows[] = {
        { "CP1 lost safety overrides (count)",         "edge", "lost_overrides", "%12.0f" },
        { "Battery unsafe over-current exposure (ms)", "edge", "exposure_ms",    "%12.1f" },
        { "Safety deadline misses (D=10 ms)",          "edge", "safety_misses",  "%12.0f" },
        { "Safety worst response R_max (ms)",          "edge", "safety_rmax_ms", "%12.3f" },
        { "Safety worst blocking on ctrl lock (ms)",   "edge", "safety_block_ms","%12.3f" },
        { "actuator_output misses (D=20 ms)",          "edge", "act_misses",     "%12.0f" },
        { "sensor_sampler misses (D=50 ms)",           "edge", "sampler_misses", "%12.0f" },
        { "Watchdog: safety task starved (alerts)",    "edge", "wd_starved",     "%12.0f" },
        { "Watchdog: invariant violated (alerts)",     "edge", "wd_invariant",   "%12.0f" },
        { "Over-current injections (critical instant)","edge", "injections",     "%12.0f" },
        { "Controller critical section max (ms)",      "edge", "opt_cs_ms",      "%12.3f" },
        { "Controller compute C_obs max (ms; IPOPT 17.6 s)", "edge", "opt_cpu_ms", "%9.1f" },
        { "Tampered frames rejected by Eq.(1) check",  "edge", "physics_rej",    "%12.0f" },
        { "Security attack tests passed",              "telemetry", "sec_passed","%12.0f" },
        { "Broker disconnect pulses handled",          "broker", "disconnects",  "%12.0f" },
        { "MsgDeliverEvent notifications",             "broker", "events",       "%12.0f" },
        { "Energy cost (JPY, Eq.(8))",                 "edge", "cost_jpy",       "%12.0f" },
        { "Average PPD (%, CS Fig.6 metric)",          "edge", "ppd",            "%12.2f" },
        { "Comfort satisfaction (%, CA Table 2)",      "edge", "comfort_pct",    "%12.1f" },
        { "Carli 2-minute local controller (ticks)",    "edge", "carli_ticks",    "%12.0f" },
    };
    for (unsigned r = 0; r < sizeof(rows) / sizeof(rows[0]); r++) {
        printf("%-44s", rows[r].label);
        for (int i = 0; i < 3; i++) if (ran[i]) printf(rows[r].fmt, res_get(modes[i], rows[r].proc, rows[r].key));
        printf("\n");
    }
    printf("\nExpected-outcome verification:\n");
    int all_ok = process_ok;
    if (ran[0]) {
        const int ok = res_get("race", "edge", "lost_overrides") > 0;
        printf("  race      : CP1 lost update reproduced (controller overwrote trip) .......... %s\n", ok ? "PASS" : "CHECK");
        all_ok &= ok;
    }
    if (ran[1]) {
        const int ok = res_get("inversion", "edge", "lost_overrides") == 0 &&
                       res_get("inversion", "edge", "safety_misses") > 0;
        printf("  inversion : CP1 fixed by mutex, CP2 priority inversion -> deadline miss .... %s\n", ok ? "PASS" : "CHECK");
        all_ok &= ok;
    }
    if (ran[2]) {
        const int ok = res_get("resolved", "edge", "lost_overrides") == 0 &&
                       res_get("resolved", "edge", "safety_misses") == 0 &&
                       res_get("resolved", "edge", "act_misses") == 0 &&
                       res_get("resolved", "edge", "sampler_misses") == 0 &&
                       res_get("resolved", "edge", "injections") > 0 &&
                       res_get("resolved", "edge", "carli_ticks") > 0;
        printf("  resolved  : PTHREAD_PRIO_INHERIT -> no lost update, all deadlines met ..... %s\n", ok ? "PASS" : "CHECK");
        all_ok &= ok;
    }
    printf("\nPer-job timing CSV for the report: %s/<mode>_jobs.csv  (tools/rta.py computes RTA)\n", log_dir());
    printf("[MAIN] ALL_EXPERIMENTS status=%s platform=%s\n", all_ok ? "PASS" : "CHECK_LOGS", sb_platform());
    return all_ok ? 0 : 1;
}
