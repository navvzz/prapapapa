#!/usr/bin/env bash
# One time, on the Jetson AGX: install mavlink-router as a service that bridges the FC to QGC.
#   bash setup_agx.sh                 # QGC laptop at 192.168.2.1
#   QGC_IP=192.168.2.10 bash setup_agx.sh
set -e
cd "$(dirname "$0")"
sudo apt-get update
sudo apt-get install -y git meson ninja-build pkg-config gcc g++ python3-pip python3-serial
sudo usermod -aG dialout "$USER"
if ! command -v mavlink-routerd >/dev/null; then
    rm -rf /tmp/mavlink-router
    git clone --recurse-submodules https://github.com/mavlink-router/mavlink-router.git /tmp/mavlink-router
    (cd /tmp/mavlink-router && meson setup build . && ninja -C build && sudo ninja -C build install)
fi
sudo mkdir -p /etc/mavlink-router
sed "s/^Address = 192.168.2.1$/Address = ${QGC_IP:-192.168.2.1}/" main.conf | sudo tee /etc/mavlink-router/main.conf >/dev/null
# use whatever name the FC really has
DEV=$(ls /dev/serial/by-id/ 2>/dev/null | grep -iE "cuav|ardupilot" | grep -E "if00$" | head -1 || true)
[ -n "$DEV" ] && sudo sed -i "s|^Device = .*|Device = /dev/serial/by-id/$DEV|" /etc/mavlink-router/main.conf
sudo systemctl daemon-reload
sudo systemctl enable --now mavlink-router
systemctl --no-pager status mavlink-router | head -5
echo "PoE cameras: give each a fixed IP on the tether subnet and put its RTSP URL in QGC (Application Settings > Video)."
