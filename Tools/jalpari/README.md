# Jalpari ArduSub (branch `jalpari-tilt4`)

4 tilting T200 pods + 4 tilt servos, `FRAME_CONFIG = 8` (JALPARI_TILT4).

## Outputs (CUAV 7-Nano / SITL)

| Output | What | SERVOn_FUNCTION |
|---|---|---|
| MAIN 1-4 | thrusters FL, FR, AL, AR (T200 ESCs) | 33-36 |
| MAIN 9-12 | tilt servos FL, FR, AL, AR | 94-97 (written by the frame code, no Lua) |
| MAIN 8 | camera tilt (from sub.parm) | 7 |

Tilt servo: `SERVOn_MIN / TRIM / MAX` = pulse at -90 / 0 / +90 deg (+ lifts the thrust axis); calibrate on the tilt rig.
Home pose +50 -50 -50 +50 deg. Parameters: `MOT_T4_FMAX` (N per unit input), `MOT_T4_MMAX` (N.m per unit input),
`MOT_T4_TILT_RATE` (rad/s), `MOT_T4_LOCK` (0 free, 1 locked at home, 2 locked in drive pose).

## Allocator

Gloria's allocator (`libraries/AP_Motors/AP_Motors6DOF_Tilt4.cpp`, C++ twin of `jalpari_sim/vectored/tilt4.py`):
priority thrust solve (level, then depth + yaw, then drive) on B(theta) for where the pods are, T200 stand-data
thrust table, pod angles by a downhill step at 50 Hz with a servo-wear rule, glide home after 3 s quiet.
The geometry (`AP_Motors6DOF_Tilt4.h`) is shared with the SITL model, so a geometry change updates both.

## Files changed

- `libraries/AP_Motors/AP_Motors6DOF.{h,cpp}`, `AP_Motors6DOF_Tilt4.{h,cpp}`: frame 8 + allocator (Gloria)
- `libraries/SITL/SIM_Submarine.{h,cpp}`, `libraries/AP_HAL_SITL/SITL_cmdline.cpp`: `jalpari` sim model (reads the tilt servos)
- `ArduSub/jalpari_tilt.cpp`, `Sub.cpp`, `Sub.h`: telemetry to QGC + `JTLT` log
- `ArduSub/joystick.cpp`: `custom_1` = lock pods in drive pose (toggle), `custom_2` = lock pods at home (toggle)
- `Tools/autotest/default_params/sub-jalpari.parm`, `Tools/autotest/pysim/vehicleinfo.py`

## Run the sim

```bash
Tools/jalpari/run_sitl.sh          # WIPE=1 to reset params; GCS_IP=x.x.x.x for QGC on another PC
~/qgc/QGroundControl-x86_64.AppImage
```
(or `sim_vehicle.py -v ArduSub -f jalpari` once MAVProxy is installed)

QGC connects by itself on UDP 14550.

**Logitech Extreme 3D Pro, no calibration needed:** leave QGC's joystick input off and run
```bash
python3 Tools/jalpari/logitech_bridge.py                          # sim
python3 Tools/jalpari/logitech_bridge.py --connect tcp:<agx-ip>:5760   # real ROV via the AGX
```
Stick = forward / sideways, twist = turn, hat up/down = up/down (`--heave lever` for the throttle lever).
Buttons (number printed on the stick): 12 arm/disarm, 8 DISARM, 2 Depth Hold, 3 Stabilize, 5 Manual,
4 lock pods in drive pose, 6 lock pods at home, 9/10 gain up/down (BTNn_FUNCTION in sub-jalpari.parm).

(Or calibrate the stick in QGC > Vehicle Setup > Joystick and use QGC's joystick instead; same buttons.)

## Telemetry in QGC

Sent at 5 Hz as NAMED_VALUE_FLOAT. In QGC: **Analyze Tools > MAVLink Inspector > NAMED_VALUE_FLOAT**, tick a
value to plot it.

| Name | Meaning |
|---|---|
| TLT1..TLT4 | pod angle sent to the servo (deg), FL FR AL AR |
| TLTT1..TLTT4 | pod angle the allocator is heading for (deg) |
| THR1..THR4 | pod thrust command (%) |
| TLTLOCK | MOT_T4_LOCK (0 free, 1 home, 2 drive pose) |

Raw PWMs: SERVO_OUTPUT_RAW (servo9-12 need QGC's MAVLink 2 extension fields). Onboard log message: `JTLT`.

## Real vehicle

```bash
Tools/jalpari/build_fc.sh                       # -> build/CUAV-7-Nano/bin/ardusub.apj
Tools/jalpari/deploy_to_agx.sh user@<agx-ip>    # copy to the AGX and flash the FC from there
```
On the AGX, once: `bash ~/jalpari_fc/setup_agx.sh` (mavlink-router service: FC USB -> QGC UDP 14550).
Then load `sub-jalpari.parm` in QGC and reboot. **Props off for the first power-up: check every pod tilts the
way TLTn says, and flip `SERVOn_REVERSED` / `MOT_n_DIRECTION` where it doesn't. (Gloria's note: NOT FLOWN YET; check every sign with the motor test.)**
