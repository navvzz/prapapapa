#!/usr/bin/env bash
# On the AGX: flash ArduSub onto the CUAV 7-Nano over USB.
# mavlink-routerd holds the port, so it is stopped while flashing and started again after.
set -e
cd "$(dirname "$0")"
APJ=${1:-ardusub.apj}
python3 -c "import serial" 2>/dev/null || pip3 install --user pyserial
sudo systemctl stop mavlink-router 2>/dev/null || true
echo "Flashing $APJ. If it waits for the bootloader, unplug and replug the FC USB."
python3 uploader.py --port '/dev/serial/by-id/*CUAV*,/dev/serial/by-id/*ArduPilot*,/dev/ttyACM*' "$APJ"
sleep 3
sudo systemctl start mavlink-router 2>/dev/null || true
echo "Done. First time on this FC: load sub-jalpari.parm in QGC (Parameters > Tools > Load from file), then reboot."
