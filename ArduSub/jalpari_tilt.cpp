#include "Sub.h"

/*
  Jalpari tilt frame telemetry (FRAME_CONFIG = 8)

  To QGC, 5 Hz, as MAVLink NAMED_VALUE_FLOAT (QGC: Analyze Tools > MAVLink Inspector, plot them there):
    TLT1..TLT4   pod angle sent to the servo, deg (FL, FR, AL, AR), 0 = flat, + lifts the thrust axis
    TLTT1..TLTT4 pod angle the allocator is heading for, deg (differs from TLTn while the servo is turning)
    THR1..THR4   thruster command, % of full ESC travel (-100..100)
    TLTLOCK      MOT_T4_LOCK: 0 = free, 1 = locked at home, 2 = locked in drive pose
  The raw PWMs are in SERVO_OUTPUT_RAW (MAIN 1-4 ESCs, MAIN 9-12 tilt servos) as on any vehicle.

  To the onboard log, 10 Hz: JTLT message (same numbers), for review in UAV Log Viewer / MAVExplorer.
 */

void Sub::jalpari_tilt_telemetry()
{
    if (!motors.is_tilt4_frame()) {
        return;
    }
    static const char *const tilt_names[]   = {"TLT1", "TLT2", "TLT3", "TLT4"};
    static const char *const target_names[] = {"TLTT1", "TLTT2", "TLTT3", "TLTT4"};
    static const char *const thrust_names[] = {"THR1", "THR2", "THR3", "THR4"};

    for (uint8_t k = 0; k < 4; k++) {
        gcs().send_named_float(tilt_names[k], motors.get_tilt_deg(k));
        gcs().send_named_float(target_names[k], motors.get_tilt_target_deg(k));
        gcs().send_named_float(thrust_names[k], 100.0f * motors.get_pod_thrust(k));
    }
    gcs().send_named_float("TLTLOCK", motors.get_tilt_lock());
    gcs().send_named_float("PHOLD", jalpari_pitch_hold_cd * 0.01f);
    gcs().send_named_float("PFF", motors.get_tilt4_pitch_ff());
    gcs().send_named_float("DFF", motors.get_tilt4_drag_ff());          // N.m nose-up, drag feed-forward
    gcs().send_named_float("VEST", motors.get_tilt4_speed_est(0));      // m/s forward, model estimate
}

void Sub::jalpari_tilt_log()
{
#if HAL_LOGGING_ENABLED
    if (!motors.is_tilt4_frame() || !should_log(MASK_LOG_MOTBATT)) {
        return;
    }
    // @LoggerMessage: JTLT
    // @Description: Jalpari tilt pods
    // @Field: TimeUS: Time since system startup
    // @Field: A1: pod 1 (FL) angle
    // @Field: A2: pod 2 (FR) angle
    // @Field: A3: pod 3 (AL) angle
    // @Field: A4: pod 4 (AR) angle
    // @Field: D1: pod 1 demanded angle
    // @Field: D2: pod 2 demanded angle
    // @Field: D3: pod 3 demanded angle
    // @Field: D4: pod 4 demanded angle
    // @Field: T1: pod 1 thrust -1..1
    // @Field: T2: pod 2 thrust
    // @Field: T3: pod 3 thrust
    // @Field: T4: pod 4 thrust
    // @Field: L: MOT_T4_LOCK (0 free, 1 home, 2 drive pose)
    AP::logger().WriteStreaming("JTLT", "TimeUS,A1,A2,A3,A4,D1,D2,D3,D4,T1,T2,T3,T4,L",
                                "sdddddddd-----", "F00000000-----", "QffffffffffffB",
                                AP_HAL::micros64(),
                                motors.get_tilt_deg(0), motors.get_tilt_deg(1), motors.get_tilt_deg(2), motors.get_tilt_deg(3),
                                motors.get_tilt_target_deg(0), motors.get_tilt_target_deg(1),
                                motors.get_tilt_target_deg(2), motors.get_tilt_target_deg(3),
                                motors.get_pod_thrust(0), motors.get_pod_thrust(1), motors.get_pod_thrust(2), motors.get_pod_thrust(3),
                                (uint8_t)motors.get_tilt_lock());
#endif
}

/*
  Jalpari pitch hold (MiniROV rev M.3).

  The tilt pods can make a pitch moment, so the ROV can sit nose-down or nose-up and stay there: needed for the
  fixed front gripper on angled ports and the seagrass sample, and to carry the SGANT level.
  ArduSub's attitude controller already holds pitch at the pilot's target; normally that target is 0 (level)
  whenever the sticks are centred. This adds a held offset the pilot steps with joystick buttons:
    custom 3 (BTNn_FUNCTION 93): nose down 5 deg
    custom 4 (BTNn_FUNCTION 94): nose up 5 deg
    custom 5 (BTNn_FUNCTION 95): back to level
  Limited to +-JALPARI_PITCH_HOLD_MAX_CD. Reset to level on disarm. Works in Stabilize and Depth Hold.
  Sent to QGC as PHOLD (deg) with the tilt telemetry. While a target is held, the forward stick still drives
  along the ROV's own nose (body frame), so "nose down 30 + forward" goes in along the gripper's line.

  It also feeds cos(pitch) to the frame's MOT_T4_PFF feed-forward (gripper load), so that moment follows attitude.
*/
static constexpr float JALPARI_PITCH_HOLD_STEP_CD = 500.0f;
static constexpr float JALPARI_PITCH_HOLD_MAX_CD = 6000.0f;

void Sub::jalpari_pitch_hold_step(int8_t dir)
{
    if (!motors.is_tilt4_frame()) {
        return;
    }
    if (dir == 0) {
        jalpari_pitch_hold_cd = 0.0f;
    } else {
        jalpari_pitch_hold_cd = constrain_float(jalpari_pitch_hold_cd + dir * JALPARI_PITCH_HOLD_STEP_CD,
                                                -JALPARI_PITCH_HOLD_MAX_CD, JALPARI_PITCH_HOLD_MAX_CD);
    }
    gcs().send_text(MAV_SEVERITY_INFO, "#Pitch hold %d deg", (int)lrintf(jalpari_pitch_hold_cd * 0.01f));
}

void Sub::jalpari_apply_pitch_hold(float &target_pitch_cd)
{
    if (!motors.is_tilt4_frame()) {
        return;
    }
    motors.set_tilt4_pitch_ff_scale(cosf(ahrs.get_pitch_rad()));
    motors.set_tilt4_att_hold();   // Stabilize / Depth Hold: the drag feed-forward (MOT_T4_DARM) may act
    if (!motors.armed()) {
        jalpari_pitch_hold_cd = 0.0f;
        return;
    }
    // pilot's stick (attitude mode) adds on top of the held angle
    target_pitch_cd = constrain_float(target_pitch_cd + jalpari_pitch_hold_cd,
                                      -JALPARI_PITCH_HOLD_MAX_CD, JALPARI_PITCH_HOLD_MAX_CD);
}
