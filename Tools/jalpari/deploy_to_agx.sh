#!/usr/bin/env bash
# From the laptop: build the CUAV 7-Nano firmware, copy it + the AGX scripts to the Jetson, flash the FC.
#   Tools/jalpari/deploy_to_agx.sh jetson@192.168.2.2
#   SKIP_BUILD=1 Tools/jalpari/deploy_to_agx.sh jetson@192.168.2.2
set -e
AGX=${1:?usage: deploy_to_agx.sh user@agx-ip}
cd "$(dirname "$0")/../.."
BOARD=${BOARD:-CUAV-7-Nano}
[ "${SKIP_BUILD:-0}" = 1 ] || Tools/jalpari/build_fc.sh
ssh "$AGX" "mkdir -p ~/jalpari_fc"
scp "build/$BOARD/bin/ardusub.apj" Tools/scripts/uploader.py \
    Tools/autotest/default_params/sub-jalpari.parm Tools/jalpari/agx/*.sh Tools/jalpari/agx/*.conf \
    "$AGX:~/jalpari_fc/"
ssh -t "$AGX" "cd ~/jalpari_fc && bash flash_fc.sh ardusub.apj"
