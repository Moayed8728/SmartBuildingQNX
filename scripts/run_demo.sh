#!/bin/sh
# run_demo.sh -- run on the QNX target (ksh) from the directory holding the binaries.
#   ./run_demo.sh            -> all three experiments, 15 s each, comparison table
#   ./run_demo.sh resolved 20
# Equivalent manual start (three terminals = three processes):
#   ./ipc_security_broker resolved &
#   ./telemetry_genai_client resolved 16 &
#   ./edge_node resolved 15
MODE=${1:-all}
SECS=${2:-15}
export SB_LOG_DIR=${SB_LOG_DIR:-/tmp/sbqnx_logs}
mkdir -p "$SB_LOG_DIR"
echo "CPUs online: $(pidin info 2>/dev/null | grep -i 'cpu' | head -1)"
./SmartBuildingQNX "$MODE" "$SECS"
echo "Logs and per-job CSV files: $SB_LOG_DIR"
