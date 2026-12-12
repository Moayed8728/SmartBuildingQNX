/*
 * sb_config.h -- real-time task set (T_i, C_i, D_i, P_i) and system constants.
 * This table is reproduced verbatim in docs/TRACEABILITY.md (Section 4).
 *
 * Priorities: QNX SCHED_FIFO, 1..63 (higher = more urgent). Assignment is
 * deadline-monotonic, with one documented exception: the watchdog sits above
 * the tasks it monitors so it can never be starved by them.
 * Time base: wall-clock milliseconds on the QNX target. The simulated building
 * runs AS_TIME_COMPRESSION faster, so T_opt = 1000 ms == the paper's 15 min.
 */
#ifndef SB_CONFIG_H
#define SB_CONFIG_H

/* ------------------------------------------------------------------------
 *  Task                Proc Owner  Type       T(ms)  D(ms) C_budget  P
 * ------------------------------------------------------------------------ */
#define PRIO_BMS_IRQ        63  /* P1 M1 sporadic IRQ  >=2000   1   0.5  : BMS over-current comparator */
#define PRIO_SAFETY         62  /* P1 M2 sporadic      >=2000  10   2.0  : hard RT safety actuator     */
#define PRIO_WATCHDOG       61  /* P1 M2 periodic        100  100   1.0  : liveness + safety invariant */
#define PRIO_CARLI_FCU       43  /* P1 M2 local Carli lab 2-min simulated control (derived) */
#define PRIO_ACT_OUTPUT     57  /* P1 M2 periodic         50   20   2.0  : drives HVAC u_z and inverter */
#define PRIO_SAMPLER        55  /* P1 M1 periodic        100   50   5.0  : 10-zone sensing + filtering  */
#define PRIO_BROKER         45  /* P2 M3 client-driven     -   20   2.0  : runs at the sender's priority */
#define PRIO_DIAG           40  /* P3 M4 sporadic      >=2000  400 120   : diagnostic dump (CPU load)   */
#define PRIO_EDGE_CMD       36  /* P1 M3 sporadic          -  500   2.0  : MsgDeliverEvent command fetch */
#define PRIO_PUBLISHER      30  /* P1 M1 periodic        200  200   5.0  : signed telemetry to broker   */
#define PRIO_OPT_CTRL            20  /* P1 M2 periodic       1000 1000 200    : optimization controller [CS Fig.2] */
#define PRIO_TELEMETRY      15  /* P3 M4 event-driven      -  500   5.0  : fetch + JSON/UDP host bridge */
#define PRIO_HARNESS        14  /* P3 M4 periodic        500  500   5.0  : fault-injection campaign     */
#define PRIO_FUZZER         12  /* P3 M4 periodic        700  700   5.0  : security attack injection    */

/* CA_DELTA_H_S=120 virtual seconds; compression=900 -> 133.333 wall ms.
 * Scheduling uses 133ms, causing <=0.25% virtual phase rounding drift.
 * [ASSIGNMENT] RTOS deadline/budget/priority chosen by team, NOT Carli. */
#define T_CARLI_FCU_MS      133
#define D_CARLI_FCU_MS      100.0
#define C_CARLI_FCU_MS      10.0
#define T_SAMPLER_MS        100
#define D_SAMPLER_MS        50.0
#define C_SAMPLER_MS        5.0
#define T_ACT_MS            50
#define D_ACT_MS            20.0
#define C_ACT_MS            2.0
#define T_WATCHDOG_MS       100
#define D_WATCHDOG_MS       100.0
#define C_WATCHDOG_MS       1.0
#define T_PUBLISHER_MS      200
#define D_PUBLISHER_MS      200.0
#define C_PUBLISHER_MS      5.0
#define T_OPT_MS            1000      /* == 15 min building time [CS Sec.III] */
#define D_OPT_MS            1000.0
#define C_OPT_MS            200.0
#define D_SAFETY_MS         10.0      /* IRQ -> safe battery command applied */
#define C_SAFETY_MS         2.0
#define D_BMS_IRQ_MS        1.0
#define T_HARNESS_MS        500
#define T_FUZZER_MS         700
#define D_TELEMETRY_MS      500.0

#define DIAG_BURST_MS       120       /* medium-priority CPU burst per anomaly (M4 stress) */
#define FAULT_ARM_FIRST_MS  2000      /* first over-current injection */
#define FAULT_ARM_EVERY_MS  2500      /* then every 2.5 s */
#define FAULT_DURATION_MS   1500      /* inverter over-current fault persists 1.5 s */
#define TRIP_HOLD_MS        300       /* trip released only after fault clears + hold */
#define WD_SAFETY_STARVED_MS 20.0     /* watchdog: pending safety event older than 2 x D */
#define WD_INVARIANT_MS     100.0     /* watchdog: over-current with trip latched */
#define TAMPER_EVERY_N      25        /* publisher: 1 in 25 frames is tampered (physics test) */

/* ------------------------------------------------------------------------
 *  Concurrency experiment modes (only the control-table lock changes)
 * ------------------------------------------------------------------------ */
typedef enum {
    SB_MODE_RACE = 0,      /* CP1 visible: no lock on the shared control table   */
    SB_MODE_INVERSION = 1, /* CP1 fixed, CP2 visible: PTHREAD_PRIO_NONE mutex     */
    SB_MODE_RESOLVED = 2   /* CP1 + CP2 fixed: PTHREAD_PRIO_INHERIT (QNX default) */
} sb_mode;

/* Pulse codes (_PULSE_CODE_MINAVAIL .. _PULSE_CODE_MAXAVAIL) */
#define SB_PC_TIMER         1
#define SB_PC_QUIT          2
#define SB_PC_FI_TRIGGER    3
#define SB_PC_ANOMALY_OC    4   /* battery over-current (BMS comparator)   */
#define SB_PC_ZONE_OVERTEMP 5   /* zone above T_upper while occupied       */
#define SB_PC_EVENT         6   /* broker -> client MsgDeliverEvent notify */

#define SB_BROKER_NAME      "sb_broker"
#define SB_DIAG_NAME        "sb_diag"
#define SB_UDP_PORT         5005

/* TraceEvent user codes shown in Momentics System Profiler */
#define TR_FI_TRIGGER       100
#define TR_BMS_IRQ          101
#define TR_SAFETY_START     102
#define TR_SAFETY_LOCKED    103
#define TR_SAFETY_DONE      104
#define TR_OPT_CS_ENTER     105
#define TR_OPT_CS_EXIT      106
#define TR_DIAG_BEGIN       107
#define TR_DIAG_END         108
#define TR_LOST_OVERRIDE    109
#define TR_WATCHDOG         110
#define TR_DEADLINE_MISS    111

#endif
