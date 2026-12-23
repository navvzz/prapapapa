/// @file	AP_Motors6DOF.h
/// @brief	Motor control class for ROVs with direct control over 6DOF (or fewer) in movement

#pragma once

#include <AP_Common/AP_Common.h>
#include <AP_Math/AP_Math.h>        // ArduPilot Mega Vector/Matrix math Library
#include <RC_Channel/RC_Channel.h>     // RC Channel Library
#include "AP_MotorsMatrix.h"

/// @class      AP_MotorsMatrix
class AP_Motors6DOF : public AP_MotorsMatrix {
public:

    AP_Motors6DOF(uint16_t speed_hz = AP_MOTORS_SPEED_DEFAULT) :
        AP_MotorsMatrix(speed_hz) {
        AP_Param::setup_object_defaults(this, var_info);
    };

    // Supported frame types
    typedef enum {
        SUB_FRAME_BLUEROV1,
        SUB_FRAME_VECTORED,
        SUB_FRAME_VECTORED_6DOF,
        SUB_FRAME_VECTORED_6DOF_90DEG,
        SUB_FRAME_SIMPLEROV_3,
        SUB_FRAME_SIMPLEROV_4,
        SUB_FRAME_SIMPLEROV_5,
        SUB_FRAME_CUSTOM,
        SUB_FRAME_JALPARI_TILT4     // Jalpari MiniROV: 4 T200s on tilt servos, no vertical thrusters (see AP_Motors6DOF_Tilt4.cpp)
    } sub_frame_t;

    // Override parent
    void setup_motors(motor_frame_class frame_class, motor_frame_type frame_type) override;

    // Override parent
    void output_min() override;

    // Map thrust input -1~1 to pwm output 1100~1900
    int16_t calc_thrust_to_pwm(float thrust_in) const;

    // output_to_motors - sends minimum values out to the motors
    void output_to_motors() override;

    void set_max_throttle(float max_throttle) { _max_throttle = max_throttle; }

    // returns a vector with roll, pitch, and yaw contributions
    Vector3f get_motor_angular_factors(int motor_number);

    // returns true if motor is enabled
    bool motor_is_enabled(int motor_number);

    bool set_reversed(int motor_number, bool reversed);

    // ---- Jalpari 4-tilt frame: read-outs for telemetry / log, lock for the joystick ----
    bool is_tilt4_frame() const { return (sub_frame_t)_active_frame_class == SUB_FRAME_JALPARI_TILT4 && _tilt4_ready; }
    float get_tilt_deg(uint8_t k) const { return k < 4 ? degrees(_t4_theta_cmd[k]) : 0.0f; }        // sent to the servo
    float get_tilt_target_deg(uint8_t k) const { return k < 4 ? degrees(_t4_target[k]) : 0.0f; }    // where it is heading
    float get_pod_thrust(uint8_t k) const { return (armed() && k < 4) ? _thrust_rpyt_out[k] : 0.0f; } // -1..1
    int8_t get_tilt_lock() const { return _t4_lock; }
    void set_tilt4_pitch_ff_scale(float s) { _t4_pff_scale = s; }   // cos(pitch), from the vehicle each loop
    float get_tilt4_pitch_ff() const { return _t4_pff * _t4_pff_scale; }
    // Bala's M.3 drag pitch feed-forward (MOT_T4_DARM): the vehicle says each loop that an attitude hold is flying
    void set_tilt4_att_hold() { _t4_att_hold_ms = AP_HAL::millis(); }
    float get_tilt4_drag_ff() const { return _t4_drag_ff; }        // N.m nose-up being added
    float get_tilt4_speed_est(uint8_t i) const { return i < 2 ? _t4_v_est[i] : 0.0f; }   // m/s forward, left (model)
    void set_tilt_lock(int8_t lock) { _t4_lock.set(constrain_int16(lock, 0, 2)); }  // 0 free, 1 home, 2 drive pose (not saved)

    // var_info for holding Parameter information
    static const struct AP_Param::GroupInfo        var_info[];

protected:
    // return current_limit as a number from 0 ~ 1 in the range throttle_min to throttle_max
    float               get_current_limit_max_throttle() override;

    //Override MotorsMatrix method
    void add_motor_raw_6dof(int8_t motor_num, float roll_fac, float pitch_fac, float yaw_fac, float climb_fac, float forward_fac, float lat_fac, uint8_t testing_order);

    void output_armed_stabilizing() override;
    void output_armed_stabilizing_vectored();
    void output_armed_stabilizing_vectored_6dof();

    // ---- Jalpari 4-tilt frame (AP_Motors6DOF_Tilt4.cpp) ----
    void tilt4_init();
    void output_armed_stabilizing_tilt4();
    void tilt4_update_servos(float dt, bool armed);
    float tilt4_cost(const float w[6], const float theta[4]) const;
    void tilt4_cost_parts(const float w[6], const float theta[4], float &miss2, float &effort2) const;
    bool tilt4_worth_moving(const float w[6], const float cur[4], const float cand[4]) const;
    void tilt4_local_target(const float w[6], float pdt, float out[4]);
    bool tilt4_ls(const float w[6], const float theta[4], float t[4]) const;
    float tilt4_thrust_load(const float w[6], const float theta[4]) const;
    float tilt4_miss_floor2(const float w[6]) const;
    void tilt4_angles_for(const float w[6], const float cur[4], float out[4]) const;
    void tilt4_solve_thrusts(const float w_level[6], const float w_hold[6], const float w_drive[6], float t[4],
                             float *drive_scale = nullptr);
    float tilt4_thrust_to_out(float thrust_n) const;
    bool  _tilt4_ready = false;
    float _t4_pinv[8][6];          // least-effort split of a wrench over the 8 virtual thrusters (h1..h4, v1..v4)
    float _t4_theta_cmd[4] {};        // rad, commanded pod angles (rate limited)
    float _t4_theta_model[4] {};      // rad, where the pods should be by now (servo model, used as the measured angle)
    float _t4_dem_hold[6] {};         // low-pass filtered demand the pods are aimed for
    float _t4_dem_drive[6] {};
    float _t4_quiet_s = 0.0f;
    float _t4_target[4] {};           // rad, where the pods are heading (decided at 50 Hz)
    float _t4_pod_acc = 0.0f;
    float _t4_stuck_s = 0.0f;
    bool  _t4_servo_setup = false;
    bool  _t4_gliding = false;
    uint32_t _t4_last_us = 0;      // servo update timer
    uint32_t _t4_stab_us = 0;      // mixer timer
    AP_Float _t4_fmax;             // N per unit of throttle / forward / lateral input
    AP_Float _t4_mmax;             // N.m per unit of roll / pitch / yaw input
    AP_Float _t4_tilt_rate;        // rad/s servo speed
    AP_Int8  _t4_lock;
    AP_Float _t4_pff;              // N.m nose-up feed-forward for a known nose-down load (MOT_T4_PFF)
    float    _t4_pff_scale = 1.0f; // cos(pitch)
    AP_Float _t4_darm;             // m: water drag acts this far below the CG (MOT_T4_DARM), 0 = off
    float    _t4_v_est[2] {};      // m/s forward, left: speed estimated from the drive push (no DVL)
    float    _t4_drag_ff = 0.0f;   // N.m nose-up added this loop (telemetry)
    uint32_t _t4_att_hold_ms = 0;  // last time the vehicle said an attitude hold is flying

    // Parameters
    AP_Int8             _motor_reverse[AP_MOTORS_MAX_NUM_MOTORS];
    AP_Float            _forwardVerticalCouplingFactor;

    float               _forward_factor[AP_MOTORS_MAX_NUM_MOTORS]; // each motors contribution to forward/backward
    float               _lateral_factor[AP_MOTORS_MAX_NUM_MOTORS];  // each motors contribution to lateral (left/right)

    float _max_throttle = 1.0f;
    // current limiting
    float _output_limited = 1.0f;
    float _batt_current_last = 0.0f;
};
