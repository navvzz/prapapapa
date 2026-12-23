/*
  Jalpari MiniROV (rev M.3) 4-tilt frame geometry, FRAME_CONFIG 8.
  Shared by the frame code (AP_Motors6DOF_Tilt4.cpp) and the SITL model (SIM_Submarine.cpp),
  so the simulator always pushes the way the allocator thinks the pods push.

  Body frame: x forward, y LEFT, z UP (CAD / sim frame), metres, about the CG.
  Pod order FL, FR, AL, AR = thrusters on MAIN 1-4, tilt servos on MAIN 9-12 (SERVOn_FUNCTION 94-97).
  At tilt theta a pod's thrust axis is T4_A*cos(theta) + z*sin(theta).
*/
#pragma once

namespace jalpari_tilt4 {

// rev M.3 (11 Dec 2026, jalpari-2027-context minirov/sim): pods at (+-146, +-146, 77) mm from the skid-bottom
// origin, CG at (2.1, 0.2, 85.3) mm (report_M3.json, everything fitted incl. stand extension, belly module, net).
// Positions below are pod centre minus CG. (M.1 was CG (12.5, -0.2, 90.7) mm.)
constexpr float T4_P[4][3] = {
    { 0.1439f,  0.1458f, -0.0083f},
    { 0.1439f, -0.1462f, -0.0083f},
    {-0.1481f,  0.1458f, -0.0083f},
    {-0.1481f, -0.1462f, -0.0083f},
};
// thrust axis at tilt 0 (flat, tangential)
constexpr float T4_A[4][3] = {
    {-0.70711f,  0.70711f, 0.0f},
    { 0.70711f,  0.70711f, 0.0f},
    {-0.70711f, -0.70711f, 0.0f},
    { 0.70711f, -0.70711f, 0.0f},
};
// hold pose (Bala's M.3 quad.py: home_deg 40, FR - AR + FL + AL -): up / down, roll, pitch and turn with no pod moving
constexpr float T4_HOME_DEG[4] = {40.0f, -40.0f, -40.0f, 40.0f};

// T200 thrust (N) at ESC pulse offsets 0, 10, 20 ... 400 us from 1500 (MOT_PWM_MIN/MAX = 1100/1900).
// Team thrust stand, 12 V (MATE27 data/t200/T200_12V_stand_data.csv; dead band +-36 us).
// The firmware turns thrust into pulses with it; the SITL model turns pulses back into thrust with it.
constexpr float T4_TABLE_STEP_US = 10.0f;
constexpr int T4_TABLE_N = 41;
constexpr float T4_TABLE_FWD[T4_TABLE_N] = {0.00f, 0.00f, 0.00f, 0.00f, 0.40f, 0.82f, 1.29f, 1.85f, 2.49f, 3.14f, 3.87f, 4.65f, 5.38f, 6.27f, 6.99f, 7.94f, 8.77f, 9.66f, 10.63f, 11.57f, 12.55f, 13.50f, 14.55f, 15.69f, 16.78f, 17.98f, 18.87f, 20.20f, 21.36f, 22.58f, 24.16f, 25.41f, 26.61f, 28.03f, 29.50f, 30.61f, 31.99f, 33.26f, 34.35f, 36.02f, 36.44f};
constexpr float T4_TABLE_REV[T4_TABLE_N] = {0.00f, 0.00f, 0.00f, 0.00f, 0.36f, 0.65f, 1.07f, 1.51f, 2.00f, 2.51f, 3.11f, 3.72f, 4.32f, 4.96f, 5.61f, 6.36f, 7.08f, 7.68f, 8.54f, 9.28f, 10.01f, 10.79f, 11.70f, 12.62f, 13.44f, 14.26f, 15.04f, 16.00f, 17.00f, 17.91f, 19.09f, 20.00f, 21.00f, 21.98f, 22.96f, 23.90f, 25.14f, 25.85f, 27.10f, 28.08f, 28.49f};

// tilt servo travel: SERVO9..12 MIN / TRIM / MAX = -90 / 0 / +90 deg
constexpr float T4_SERVO_RANGE_DEG = 90.0f;

}  // namespace jalpari_tilt4
