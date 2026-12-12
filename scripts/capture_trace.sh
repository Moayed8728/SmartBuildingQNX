#!/bin/sh
# capture_trace.sh -- record a kernel event trace (.kev) of one experiment for
# Momentics System Profiler. Run as root on the QNX target.
#   ./capture_trace.sh inversion 12
#   ./capture_trace.sh resolved 12
# Then copy /tmp/sbqnx_logs/sb_<mode>.kev to the host (Momentics Target
# Navigator / Target File System view) and open it with System Profiler.
# In the Timeline view filter on processes edge_node / telemetry_genai_client
# and the user events 100-111 (sb_config.h TR_*): FI trigger, BMS IRQ,
# safety start / locked / done, EMS critical section enter / exit, diag dump.
# NOTE: tracelogger options can differ slightly between SDP releases; check
#       'use tracelogger'. GUI alternative: Momentics > Run > Profile > System
#       Profiler (Kernel Event Trace), then run ./SmartBuildingQNX <mode> 12.
MODE=${1:-resolved}
SECS=${2:-12}
export SB_LOG_DIR=${SB_LOG_DIR:-/tmp/sbqnx_logs}
mkdir -p "$SB_LOG_DIR"
OUT="$SB_LOG_DIR/sb_${MODE}.kev"
tracelogger -w -s $((SECS + 4)) -f "$OUT" &
TL=$!
sleep 1
./SmartBuildingQNX "$MODE" "$SECS"
wait $TL
ls -l "$OUT"
