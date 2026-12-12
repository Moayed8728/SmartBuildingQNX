/*
 * fault_injection.c -- MEMBER 4: Fault-Injection Test Harness hook (in P1)
 *
 * Member 4's harness (Process 3) posts FAULT_ARM commands through the
 * security broker; the broker notifies P1 with MsgDeliverEvent and the
 * command thread calls fi_arm().
 *
 * Worst-case phasing ("critical instant", Liu & Layland 1973): the armed
 * fault fires at the instant the low-priority optimization controller has just
 * locked the shared
 * control table. This is the worst case for blocking of the safety task, so
 * every run reproduces the hazard deterministically instead of waiting for a
 * lucky coincidence. The hook only sends a pulse; it changes no shared data.
 */
#include "edge.hpp"

static atomic_int armed_ms;

void fi_arm(int duration_ms) { atomic_store(&armed_ms, duration_ms); }

void fi_critical_instant(void) {
    const int d = atomic_exchange(&armed_ms, 0);
    if (d <= 0) return;
    atomic_fetch_add(&g.injections, 1);
    atomic_store(&g.fi_time_us, sb_now_us());
    sb_trace(TR_FI_TRIGGER, "FI critical instant (controller holds ctrl table)");
    /* BMS IRQ thread (prio 63) preempts the optimization controller (prio 20) immediately. */
    sb_chan_send(&g.irq_chan, PRIO_BMS_IRQ, SB_PC_FI_TRIGGER, d);
}
