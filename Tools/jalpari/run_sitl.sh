#!/usr/bin/env bash
# Jalpari ArduSub SITL (4 tilting thrusters). QGC on this PC auto-connects on UDP 14550.
#   Tools/jalpari/run_sitl.sh            # build if needed, then run
#   WIPE=1 Tools/jalpari/run_sitl.sh     # reset all parameters to the jalpari defaults
#   GCS_IP=192.168.2.1 Tools/jalpari/run_sitl.sh   # send to QGC on another machine
set -e
if PID=$(pgrep -d " " -f "^[^ ]*/bin/ardusub --model jalpari"); then
    echo "Jalpari SITL is already running (pid $PID); QGC should already be connected."
    echo "To restart it: pkill -f 'bin/ardusub --model jalpari'  then run this again."
    exit 1
fi
cd "$(dirname "$0")/../.."
ROOT=$PWD
[ -x build/sitl/bin/ardusub ] || { ./waf configure --board sitl && ./waf sub; }
mkdir -p "$HOME/jalpari_sitl" && cd "$HOME/jalpari_sitl"
EXTRA=()
[ "${WIPE:-0}" = 1 ] && EXTRA+=(-w)
exec "$ROOT/build/sitl/bin/ardusub" --model jalpari -I0 --speedup 1 \
  --home 33.810313,-118.393867,0,185 \
  --defaults "$ROOT/Tools/autotest/default_params/sub.parm,$ROOT/Tools/autotest/default_params/sub-jalpari.parm" \
  --serial0 "udpclient:${GCS_IP:-127.0.0.1}:14550" \
  --serial1 tcp:5762 "${EXTRA[@]}"
