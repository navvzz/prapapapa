/*
   Jalpari MiniROV (rev M.3, Bala's 20 Dec thruster logic) frame for ArduSub: 4 Blue Robotics T200s, each on a tilt servo, NO vertical thrusters.
   FRAME_CONFIG = 8 (SUB_FRAME_JALPARI_TILT4).

   This is the C++ twin of jalpari_sim/vectored/tilt4.py (MATE27 repo). Same maths, same names, so a change can be
   tried in the sim first and then copied here.

   Wiring (FC outputs):
     MAIN 1..4  thrusters FL, FR, AL, AR      (SERVO1..4_FUNCTION = 33..36, Motor1..4)
     MAIN 9..12 tilt servos FL, FR, AL, AR    (SERVO9..12_FUNCTION = 94..97, Script1..4; written from here, no Lua)

   Body frame used inside this file: x forward, y LEFT, z UP (the CAD / sim frame). ArduSub's inputs are converted
   once, in output_armed_stabilizing_tilt4().

   Each tick (the main loop rate, 400 Hz on the 7-Nano):
     1. wrench wanted = ArduSub's roll / pitch / yaw / throttle / forward / lateral inputs x T4_MMAX / T4_FMAX
     2. THRUSTS for where the pods are now: weighted, damped least squares on the 6x4 B(theta), in priority order
        (level: roll + pitch, then hold: depth + yaw, then drive: forward + lateral), each scaled to the T200 limits
     3. POD ANGLES (50 Hz): one step downhill on cost(theta) = weighted miss^2 + 0.002 thrust^2 for the filtered
        demand, from where the pods are now; rate limited to T4_TILT_RATE with a 1.5 deg dead band. Quiet for 3 s:
        glide back to the hold pose (+40 -40 -40 +40, Bala's M.3 home_deg).
     ESC: MOT_PWM_MIN/MAX 1100/1900, 1500 = stop; thrust -> pulse through the T200 table below (stand data goes there).
     Tilt servos: angle -> pulse through SERVO9..12_MIN/TRIM/MAX/REVERSED (calibrate on the tilt rig).

   NOT FLOWN YET. Test order: SITL with the Jalpari sim -> bench with props off (motor test, servo directions) ->
   tank. Check every sign with the motor test before the first dive (see docs in the MATE27 repo).
*/

#include "AP_Motors6DOF.h"
#include "AP_Motors6DOF_Tilt4.h"
#include <SRV_Channel/SRV_Channel.h>
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

using namespace jalpari_tilt4;

namespace {

// geometry (T4_P, T4_A, T4_HOME_DEG) lives in AP_Motors6DOF_Tilt4.h, shared with the SITL model

// T200 thrust (N) at ESC pulse offsets 0, 10, 20 ... 400 us from 1500 (MOT_PWM_MIN/MAX = 1100/1900).
// From the team's thrust stand, 12 V (data/t200/T200_12V_stand_data.csv in the MATE27 repo; dead band +-36 us).
// Regenerate with: python3 tools/t200_table.py data/t200/T200_12V_stand_data.csv
// T200 table (T4_TABLE_*) lives in AP_Motors6DOF_Tilt4.h, shared with the SITL model
constexpr float T4_FWD_N = T4_TABLE_FWD[T4_TABLE_N - 1];
constexpr float T4_REV_N = T4_TABLE_REV[T4_TABLE_N - 1];
constexpr float T4_TILT_MAX = 1.45f;         // rad (83 deg, Bala's M.3 tilt_max; servo range is +-90 deg)
constexpr float T4_W[6] = {1.0f, 1.0f, 1.0f, 1.0f / 0.15f, 1.0f / 0.15f, 1.0f / 0.20f};  // N vs N.m on one scale
constexpr float T4_DAMPING = 0.02f;
constexpr float T4_HOME_VEC_N = 1.0f;        // N: no pod pushing harder than this for 3 s = go home
constexpr float T4_DEADBAND = 0.026f;        // rad (1.5 deg): smaller changes don't move the servos
constexpr float T4_FILTER_HOLD_S = 0.30f;    // demand filters for the pod angles
constexpr float T4_FILTER_DRIVE_S = 0.12f;
constexpr float T4_HOME_AFTER_S = 3.0f;
constexpr float T4_HOME_RATE = 0.5f;         // rad/s
constexpr float T4_FULL_US = 400.0f;         // 1500 +- 400 us
constexpr float T4_EFFORT_W = 0.002f;        // pod cost: weight on thrust^2 next to the weighted miss^2
constexpr float T4_LOCAL_STEP = 0.15f;       // rad: largest step downhill per pod decision
constexpr float T4_POD_DT = 0.02f;           // s: pod decisions at 50 Hz (thrusts every loop)
constexpr float T4_MISS_TOL = 0.05f;         // servo wear rule, see tilt4_worth_moving()
constexpr float T4_MISS_ABS_N = 1.0f;
constexpr float T4_EFFORT_TOL = 0.3f;
constexpr float T4_BUSY_LOAD = 0.5f;        // a thruster over half its limit = worth re-aiming for less effort
constexpr float T4_STUCK_AFTER_S = 0.1f;
constexpr float T4_WASTE_N = 4.0f;          // N (rms of all four): below this, never re-aim just to save thrust
constexpr float T4_OPT_MAX = 1.309f;         // rad (75 deg): pods aim inside this, servo range stays T4_TILT_MAX
constexpr float T4_FLIP_RATIO = 0.35f;
// tilt lock poses (MOT_T4_LOCK): 1 = home, 2 = drive (can still go forward, hold depth and turn)
constexpr float T4_LOCK_DRIVE_DEG[4] = {-45.0f, -45.0f, 45.0f, 45.0f};

// Bala's M.3 drag feed-forward (ForNano7 control.py, 20 Dec 2026): speed model with no velocity sensor
constexpr float T4_DRAG_LIN[2] = {5.0f, 5.0f};       // N per m/s, forward / sideways
constexpr float T4_DRAG_QUAD[2] = {40.0f, 45.0f};    // N per (m/s)^2 (Stonefish fit, no-DVL tuning)
constexpr float T4_SURGE_MASS[2] = {16.0f, 18.0f};   // kg: ROV + water it drags along
constexpr float T4_V_EST_MAX = 1.5f;                 // m/s: sanity clamp on the estimate
constexpr uint32_t T4_ATT_HOLD_TIMEOUT_MS = 200;

// column of the wrench matrix for a push along d at p: [d ; p x d]
void wrench_col(const float p[3], const float d[3], float out[6])
{
    out[0] = d[0]; out[1] = d[1]; out[2] = d[2];
    out[3] = p[1] * d[2] - p[2] * d[1];
    out[4] = p[2] * d[0] - p[0] * d[2];
    out[5] = p[0] * d[1] - p[1] * d[0];
}

// solve M x = b in place (n <= 6), Gauss-Jordan with partial pivoting. false if singular
bool solve(float M[6][6], float b[6], int n)
{
    for (int c = 0; c < n; c++) {
        int piv = c;
        for (int r = c + 1; r < n; r++) {
            if (fabsf(M[r][c]) > fabsf(M[piv][c])) {
                piv = r;
            }
        }
        if (fabsf(M[piv][c]) < 1e-9f) {
            return false;
        }
        if (piv != c) {
            for (int k = 0; k < n; k++) {
                const float t = M[c][k]; M[c][k] = M[piv][k]; M[piv][k] = t;
            }
            const float t = b[c]; b[c] = b[piv]; b[piv] = t;
        }
        for (int r = 0; r < n; r++) {
            if (r == c) {
                continue;
            }
            const float f = M[r][c] / M[c][c];
            for (int k = c; k < n; k++) {
                M[r][k] -= f * M[c][k];
            }
            b[r] -= f * b[c];
        }
    }
    for (int c = 0; c < n; c++) {
        b[c] /= M[c][c];
    }
    return true;
}

// B(theta) column k
void b_col(int k, float theta, float out[6])
{
    const float c = cosf(theta), s = sinf(theta);
    const float d[3] = {T4_A[k][0] * c, T4_A[k][1] * c, s};
    wrench_col(T4_P[k], d, out);
}

}  // namespace

void AP_Motors6DOF::tilt4_init()
{
    // least-effort split: pinv(W A) W, with A = [h columns | v columns] (6 x 8), full row rank
    float A[6][8];
    for (int k = 0; k < 4; k++) {
        float col[6];
        wrench_col(T4_P[k], T4_A[k], col);
        for (int r = 0; r < 6; r++) {
            A[r][k] = T4_W[r] * col[r];
        }
        const float up[3] = {0.0f, 0.0f, 1.0f};
        wrench_col(T4_P[k], up, col);
        for (int r = 0; r < 6; r++) {
            A[r][4 + k] = T4_W[r] * col[r];
        }
    }
    // pinv = A^T (A A^T)^-1, built one column of (A A^T)^-1 at a time; then times W on the right
    for (int j = 0; j < 6; j++) {
        float M[6][6], e[6] = {};
        for (int r = 0; r < 6; r++) {
            for (int c = 0; c < 6; c++) {
                float s = 0.0f;
                for (int k = 0; k < 8; k++) {
                    s += A[r][k] * A[c][k];
                }
                M[r][c] = s;
            }
        }
        e[j] = 1.0f;
        if (!solve(M, e, 6)) {
            _tilt4_ready = false;
            return;
        }
        for (int k = 0; k < 8; k++) {
            float s = 0.0f;
            for (int r = 0; r < 6; r++) {
                s += A[r][k] * e[r];
            }
            _t4_pinv[k][j] = s * T4_W[j];
        }
    }
    for (int k = 0; k < 4; k++) {
        _t4_theta_cmd[k] = _t4_theta_model[k] = _t4_target[k] = radians(T4_HOME_DEG[k]);
    }
    _t4_pod_acc = 0.0f;
    for (int r = 0; r < 6; r++) {
        _t4_dem_hold[r] = _t4_dem_drive[r] = 0.0f;
    }
    _t4_quiet_s = 0.0f;
    _t4_last_us = 0;
    _t4_stab_us = 0;
    _tilt4_ready = true;
}

// T200 thrust (N) -> ArduSub's -1..1 motor output (1500 +- 400 us), by the stand table
float AP_Motors6DOF::tilt4_thrust_to_out(float thrust_n) const
{
    const float *tab = thrust_n >= 0.0f ? T4_TABLE_FWD : T4_TABLE_REV;
    const float f = fabsf(thrust_n);
    if (f < 1e-3f) {
        return 0.0f;
    }
    // first table step that makes any thrust (end of the ESC dead band)
    int i0 = 1;
    while (i0 < T4_TABLE_N - 1 && tab[i0] <= 0.0f) {
        i0++;
    }
    if (f <= tab[i0]) {
        return copysignf(i0 * T4_TABLE_STEP_US / T4_FULL_US, thrust_n);   // smallest pulse that spins it
    }
    for (int i = i0 + 1; i < T4_TABLE_N; i++) {
        if (f <= tab[i]) {
            const float x = (i - 1) + (f - tab[i - 1]) / MAX(tab[i] - tab[i - 1], 1e-6f);
            return copysignf(x * T4_TABLE_STEP_US / T4_FULL_US, thrust_n);
        }
    }
    return copysignf(1.0f, thrust_n);
}

// how badly pose theta can make wrench w with thrust alone: weighted miss^2 + a little effort (tilt4.py cost)
float AP_Motors6DOF::tilt4_cost(const float w[6], const float theta[4]) const
{
    float miss2, effort2;
    tilt4_cost_parts(w, theta, miss2, effort2);
    return miss2 + T4_EFFORT_W * effort2;
}

// damped, weighted least-squares thrusts for wrench w at pose theta (no limits)
bool AP_Motors6DOF::tilt4_ls(const float w[6], const float theta[4], float t[4]) const
{
    float Bw[6][4];
    for (int k = 0; k < 4; k++) {
        float col[6];
        b_col(k, theta[k], col);
        for (int r = 0; r < 6; r++) {
            Bw[r][k] = T4_W[r] * col[r];
        }
    }
    float M[6][6] = {}, b[6] = {}, fro2 = 0.0f;
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            float s = 0.0f;
            for (int r = 0; r < 6; r++) {
                s += Bw[r][i] * Bw[r][j];
            }
            M[i][j] = s;
        }
        fro2 += M[i][i];
        float s = 0.0f;
        for (int r = 0; r < 6; r++) {
            s += Bw[r][i] * T4_W[r] * w[r];
        }
        b[i] = s;
    }
    for (int i = 0; i < 4; i++) {
        M[i][i] += sq(T4_DAMPING) * fro2;
    }
    if (!solve(M, b, 4)) {
        return false;
    }
    for (int k = 0; k < 4; k++) {
        t[k] = b[k];
    }
    return true;
}

void AP_Motors6DOF::tilt4_cost_parts(const float w[6], const float theta[4], float &miss2, float &effort2) const
{
    miss2 = 0.0f;
    effort2 = 0.0f;
    float t[4];
    if (!tilt4_ls(w, theta, t)) {
        miss2 = 1e9f;
        return;
    }
    for (int r = 0; r < 6; r++) {
        float made = 0.0f;
        for (int k = 0; k < 4; k++) {
            float col[6];
            b_col(k, theta[k], col);
            made += col[r] * t[k];
        }
        miss2 += sq(T4_W[r] * (made - w[r]));
    }
    for (int k = 0; k < 4; k++) {
        effort2 += sq(t[k]);
        // thrust past a T200's limit counts as miss (smooth, keeps the gradient useful)
        miss2 += sq(MAX(t[k] - T4_FWD_N, 0.0f)) + sq(MAX(-T4_REV_N - t[k], 0.0f));
    }
}

// largest |thrust| / limit pose theta needs for w (tilt4.py thrust_load)
float AP_Motors6DOF::tilt4_thrust_load(const float w[6], const float theta[4]) const
{
    float t[4];
    if (!tilt4_ls(w, theta, t)) {
        return 1e3f;
    }
    float load = 0.0f;
    for (int k = 0; k < 4; k++) {
        load = MAX(load, t[k] > 0.0f ? t[k] / T4_FWD_N : -t[k] / T4_REV_N);
    }
    return load;
}

// servo wear rule (tilt4.py worth_moving): move only if the pose can't make the demand (miss over 5 % of it and
// over 1 N) and the step helps, or a thruster works hard (over half its limit) and the step lowers the cost, or the
// step saves 30 % of the thrust. Otherwise thrust alone does it and the pods stay still.
bool AP_Motors6DOF::tilt4_worth_moving(const float w[6], const float cur[4], const float cand[4]) const
{
    float m_cur, e_cur, m_c, e_c;
    tilt4_cost_parts(w, cur, m_cur, e_cur);
    tilt4_cost_parts(w, cand, m_c, e_c);
    const float floor2 = tilt4_miss_floor2(w);
    if (m_cur > floor2) {
        return m_c < m_cur;
    }
    if (tilt4_thrust_load(w, cur) > T4_BUSY_LOAD) {
        return m_c + T4_EFFORT_W * e_c < m_cur + T4_EFFORT_W * e_cur && m_c <= floor2;
    }
    return e_c < (1.0f - T4_EFFORT_TOL) * e_cur && m_c <= floor2;
}

float AP_Motors6DOF::tilt4_miss_floor2(const float w[6]) const
{
    float size2 = 1e-9f;
    for (int r = 0; r < 6; r++) {
        size2 += sq(T4_W[r] * w[r]);
    }
    return MAX(sq(T4_MISS_TOL) * size2, sq(T4_MISS_ABS_N));
}

// pod angles for the least-effort split (tilt4.py angles_for): each pod turns the short way to its ideal line
void AP_Motors6DOF::tilt4_angles_for(const float w[6], const float cur[4], float out[4]) const
{
    const float flip = radians(90.0f) * T4_FLIP_RATIO;
    for (int k = 0; k < 4; k++) {
        float h = 0.0f, v = 0.0f;
        for (int r = 0; r < 6; r++) {
            h += _t4_pinv[k][r] * w[r];
            v += _t4_pinv[4 + k][r] * w[r];
        }
        out[k] = cur[k];
        const float mag2 = h * h + v * v;
        if (mag2 < 1e-12f) {
            continue;
        }
        float d = fmodf(atan2f(v, h) - cur[k] + M_PI_2, M_PI);
        if (d < 0.0f) {
            d += M_PI;
        }
        d -= M_PI_2;
        d *= mag2 / (mag2 + T4_HOME_VEC_N * T4_HOME_VEC_N);
        float th = cur[k] + d;
        if (fabsf(th) > T4_TILT_MAX) {
            if (fabsf(th) - T4_TILT_MAX > flip) {
                th -= copysignf(M_PI, th);
            }
            th = constrain_float(th, -T4_TILT_MAX, T4_TILT_MAX);
        }
        out[k] = th;
    }
}

// where the pods should head (tilt4.py choose_target): one step downhill on tilt4_cost from where the pods are, plus
// part of the way to the ideal pose when the local step is stuck for 0.1 s. Aims stay inside +-75 deg so a little
// flat push is always left. Then the wear rule decides if moving is worth it.
void AP_Motors6DOF::tilt4_local_target(const float w[6], float pdt, float out[4])
{
    const float *cur = _t4_theta_cmd;
    for (int k = 0; k < 4; k++) {
        out[k] = cur[k];
    }
    const float j_cur = tilt4_cost(w, cur);
    float g[4], gn2 = 0.0f;
    const float h = 0.02f;
    for (int k = 0; k < 4; k++) {
        float tp[4], tm[4];
        for (int i = 0; i < 4; i++) {
            tp[i] = tm[i] = cur[i];
        }
        tp[k] = constrain_float(cur[k] + h, -T4_OPT_MAX, T4_OPT_MAX);
        tm[k] = constrain_float(cur[k] - h, -T4_OPT_MAX, T4_OPT_MAX);
        g[k] = (tilt4_cost(w, tp) - tilt4_cost(w, tm)) / (2.0f * h);
        gn2 += sq(g[k]);
    }
    float best[4], j_best = j_cur, j_local = j_cur;
    for (int k = 0; k < 4; k++) {
        best[k] = cur[k];
    }
    if (gn2 > 1e-18f) {
        const float gn = sqrtf(gn2);
        float step = T4_LOCAL_STEP;
        for (int n = 0; n < 6; n++) {
            float cand[4];
            for (int k = 0; k < 4; k++) {
                cand[k] = constrain_float(cur[k] - step * g[k] / gn, -T4_OPT_MAX, T4_OPT_MAX);
            }
            const float jc = tilt4_cost(w, cand);
            if (jc < j_cur) {
                for (int k = 0; k < 4; k++) {
                    best[k] = cand[k];
                }
                j_best = j_local = jc;
                break;
            }
            step *= 0.5f;
        }
    }
    // stuck: the pose can't make the demand (or a thruster is near its limit) and the local step barely helps
    float m_cur, e_cur;
    tilt4_cost_parts(w, cur, m_cur, e_cur);
    const float floor2 = tilt4_miss_floor2(w);
    float ideal[4];
    tilt4_angles_for(w, cur, ideal);
    for (int k = 0; k < 4; k++) {
        ideal[k] = constrain_float(ideal[k], -T4_OPT_MAX, T4_OPT_MAX);
    }
    // or wasteful: the ideal pose needs far less thrust (thrusters fighting, e.g. a gentle climb with flat pods);
    // only once the thrusters do real work, so noise never moves the pods
    float m_id, e_id;
    tilt4_cost_parts(w, ideal, m_id, e_id);
    const bool wasteful = sqrtf(e_cur) > T4_WASTE_N && e_id < (1.0f - T4_EFFORT_TOL) * e_cur && m_id <= floor2;
    const bool stuck = ((m_cur > floor2 || tilt4_thrust_load(w, cur) > T4_BUSY_LOAD) && j_local > 0.9f * j_cur) ||
                       wasteful;
    _t4_stuck_s = stuck ? _t4_stuck_s + pdt : 0.0f;
    if (_t4_stuck_s >= T4_STUCK_AFTER_S) {
        const float fr[3] = {0.25f, 0.5f, 1.0f};
        for (int n = 0; n < 3; n++) {
            float cand[4];
            for (int k = 0; k < 4; k++) {
                cand[k] = constrain_float(cur[k] + fr[n] * (ideal[k] - cur[k]), -T4_OPT_MAX, T4_OPT_MAX);
            }
            const float jc = tilt4_cost(w, cand);
            if (jc < j_best) {
                j_best = jc;
                for (int k = 0; k < 4; k++) {
                    best[k] = cand[k];
                }
            }
        }
    }
    const bool go = j_best < j_cur &&
                    ((wasteful && _t4_stuck_s >= T4_STUCK_AFTER_S) || tilt4_worth_moving(w, cur, best));
    if (go) {
        for (int k = 0; k < 4; k++) {
            out[k] = best[k];
        }
    }
}

// thrusts for where the pods are, priority level -> hold -> drive (see tilt4.py solve_thrusts)
void AP_Motors6DOF::tilt4_solve_thrusts(const float w_level[6], const float w_hold[6], const float w_drive[6], float t[4],
                                        float *drive_scale)
{
    if (drive_scale != nullptr) {
        *drive_scale = 0.0f;
    }
    float Bw[6][4];
    for (int k = 0; k < 4; k++) {
        float col[6];
        b_col(k, _t4_theta_model[k], col);
        for (int r = 0; r < 6; r++) {
            Bw[r][k] = T4_W[r] * col[r];
        }
    }
    // normal matrix with damping (scaled to the matrix size)
    float N[4][4], fro2 = 0.0f;
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            float s = 0.0f;
            for (int r = 0; r < 6; r++) {
                s += Bw[r][i] * Bw[r][j];
            }
            N[i][j] = s;
        }
        fro2 += N[i][i];
    }
    const float mu2 = sq(T4_DAMPING) * fro2;      // ~ (damping x ||B||)^2
    const float *levels[3] = {w_level, w_hold, w_drive};
    for (int k = 0; k < 4; k++) {
        t[k] = 0.0f;
    }
    for (int L = 0; L < 3; L++) {
        float M[6][6] = {}, b[6] = {};
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                M[i][j] = N[i][j] + (i == j ? mu2 : 0.0f);
            }
            float s = 0.0f;
            for (int r = 0; r < 6; r++) {
                s += Bw[r][i] * T4_W[r] * levels[L][r];
            }
            b[i] = s;
        }
        if (!solve(M, b, 4)) {
            continue;
        }
        // biggest a in [0, 1] keeping every thruster inside -REV..+FWD
        float a = 1.0f;
        for (int k = 0; k < 4; k++) {
            if (b[k] > 1e-6f) {
                a = MIN(a, (T4_FWD_N - t[k]) / b[k]);
            } else if (b[k] < -1e-6f) {
                a = MIN(a, (-T4_REV_N - t[k]) / b[k]);
            }
        }
        a = MAX(a, 0.0f);
        if (a < 1.0f) {
            limit.set_rpy(true);
            limit.set_throttle(true);
        }
        for (int k = 0; k < 4; k++) {
            t[k] += a * b[k];
        }
        if (L == 2 && drive_scale != nullptr) {
            *drive_scale = a;
        }
    }
}

void AP_Motors6DOF::output_armed_stabilizing_tilt4()
{
    if (!_tilt4_ready) {
        for (int k = 0; k < 4; k++) {
            _thrust_rpyt_out[k] = 0.0f;
        }
        return;
    }
    limit.set_all(false);

    // ArduSub inputs (NED body: roll right-down +, pitch nose-up +, yaw clockwise +, throttle up +, forward +,
    // lateral right +) -> wrench in FLU (N, N.m). Signs: CHECK with the motor test before the first dive.
    const float F = _t4_fmax, Mm = _t4_mmax;
    const float roll = (_roll_in + _roll_in_ff) * Mm;
    const float pitch = (_pitch_in + _pitch_in_ff) * Mm;
    const float yaw = (_yaw_in + _yaw_in_ff) * Mm;
    const float thr = get_throttle_bidirectional() * F;
    // MOT_T4_PFF: nose-up feed-forward for a load in the front gripper. FLU: +My = nose down, so subtract.
    const float w_level[6] = {0, 0, 0, roll, -pitch - get_tilt4_pitch_ff(), 0};
    const float w_hold[6] = {0, 0, thr, 0, 0, -yaw};
    float w_drive[6] = {_forward_in * F, -_lateral_in * F, 0, 0, 0, 0};

    const uint32_t now = AP_HAL::micros();
    const float dt = _t4_stab_us == 0 ? 0.0025f : constrain_float((now - _t4_stab_us) * 1e-6f, 0.0005f, 0.05f);
    _t4_stab_us = now;

    // Bala's M.3 drag feed-forward (ForNano7 control.py, 20 Dec 2026). The water's drag on the low skids, stand and
    // belly plate acts MOT_T4_DARM below the CG: it tips the nose down going forward (up going back) and rolls the
    // ROV going sideways. Cancelled in advance from the speed the ROV is going, so it keeps acting while braking
    // (braking reverses the push, but the ROV still moves forward). There is no DVL: the speed comes from the model
    // below. Only while an attitude hold flies (Stabilize, Depth Hold), as in Bala's code (cmd.att_hold).
    // FLU: drag force -Fd at (0, 0, -arm): its moment is (-arm*Fd_y, +arm*Fd_x, 0); add the opposite.
    const float arm = _t4_darm;
    _t4_drag_ff = 0.0f;
    if (arm > 0.0f && AP_HAL::millis() - _t4_att_hold_ms < T4_ATT_HOLD_TIMEOUT_MS) {
        float Fd[2];
        for (int i = 0; i < 2; i++) {
            Fd[i] = T4_DRAG_LIN[i] * _t4_v_est[i] + T4_DRAG_QUAD[i] * _t4_v_est[i] * fabsf(_t4_v_est[i]);
        }
        w_drive[3] += arm * Fd[1];
        w_drive[4] -= arm * Fd[0];
        _t4_drag_ff = arm * Fd[0];
    }

    float t[4], drive_scale = 0.0f;
    tilt4_solve_thrusts(w_level, w_hold, w_drive, t, &drive_scale);
    for (int k = 0; k < 4; k++) {
        // MOT_n_DIRECTION = -1: this thruster's ESC/motor is wired (or the prop mounted) the other way round, so
        // the same push needs the opposite command. Same as the stock frames (_motor_reverse), set in the GUI.
        _thrust_rpyt_out[k] = (_motor_reverse[k] < 0 ? -1.0f : 1.0f) * tilt4_thrust_to_out(t[k]);
    }

    // Speed estimate with no velocity sensor (Bala's v_est): the ROV (mass + water it drags along) pushed by the
    // drive force the thrusters were actually given this loop, against the drag model.
    for (int i = 0; i < 2; i++) {
        const float v = _t4_v_est[i];
        const float push = drive_scale * w_drive[i];
        const float dv = (push - T4_DRAG_LIN[i] * v - T4_DRAG_QUAD[i] * v * fabsf(v)) / T4_SURGE_MASS[i] * dt;
        _t4_v_est[i] = constrain_float(v + dv, -T4_V_EST_MAX, T4_V_EST_MAX);
    }

    // feed the pod-angle demand filters (the servos themselves are written in tilt4_update_servos)
    const float a_h = 1.0f - expf(-dt / T4_FILTER_HOLD_S);
    const float a_d = 1.0f - expf(-dt / T4_FILTER_DRIVE_S);
    for (int r = 0; r < 6; r++) {
        _t4_dem_hold[r] += a_h * (w_level[r] + w_hold[r] - _t4_dem_hold[r]);
        _t4_dem_drive[r] += a_d * (w_drive[r] - _t4_dem_drive[r]);
    }
}

// called every loop from output_to_motors(), armed or not
void AP_Motors6DOF::tilt4_update_servos(float dt, bool armed)
{
    if (!_t4_servo_setup) {
        // +-90 deg in centidegrees: SERVO9..12_MIN / _TRIM / _MAX / _REVERSED then map angle -> pulse. Calibrate
        // them on the tilt rig: MIN = pulse at -90 deg, TRIM = level, MAX = +90 deg (+ lifts the thrust axis).
        for (int k = 0; k < 4; k++) {
            SRV_Channels::set_angle(SRV_Channel::Function(SRV_Channel::k_scripting1 + k), 9000);
        }
        _t4_servo_setup = true;
    }
    if (!armed) {
        for (int r = 0; r < 6; r++) {
            _t4_dem_hold[r] = _t4_dem_drive[r] = 0.0f;
        }
        _t4_v_est[0] = _t4_v_est[1] = 0.0f;
        _t4_drag_ff = 0.0f;
        _t4_quiet_s = T4_HOME_AFTER_S + 1.0f;
    }
    _t4_pod_acc += dt;
    if (_t4_pod_acc >= T4_POD_DT) {
        const float pdt = _t4_pod_acc;
        _t4_pod_acc = 0.0f;
        float dem[6];
        for (int r = 0; r < 6; r++) {
            dem[r] = _t4_dem_hold[r] + _t4_dem_drive[r];
        }
        // strongest ideal push of any pod (least-effort split): below T4_HOME_VEC_N for 3 s = nothing to do
        float strongest = 0.0f;
        for (int k = 0; k < 4; k++) {
            float h = 0.0f, v = 0.0f;
            for (int r = 0; r < 6; r++) {
                h += _t4_pinv[k][r] * dem[r];
                v += _t4_pinv[4 + k][r] * dem[r];
            }
            strongest = MAX(strongest, sqrtf(h * h + v * v));
        }
        _t4_quiet_s = strongest < T4_HOME_VEC_N ? _t4_quiet_s + pdt : 0.0f;
        _t4_gliding = _t4_quiet_s > T4_HOME_AFTER_S;
        const int8_t lock = _t4_lock;
        if (lock == 1 || lock == 2) {
            _t4_gliding = false;
            for (int k = 0; k < 4; k++) {
                _t4_target[k] = radians(lock == 2 ? T4_LOCK_DRIVE_DEG[k] : T4_HOME_DEG[k]);
            }
        } else if (_t4_gliding) {
            for (int k = 0; k < 4; k++) {
                _t4_target[k] = radians(T4_HOME_DEG[k]);
            }
        } else {
            tilt4_local_target(dem, pdt, _t4_target);
        }
        for (int k = 0; k < 4; k++) {
            if (fabsf(_t4_target[k] - _t4_theta_cmd[k]) <= T4_DEADBAND) {
                _t4_target[k] = _t4_theta_cmd[k];
            }
        }
    }
    const float rate = MAX(float(_t4_tilt_rate), 0.1f);
    const float step = (_t4_gliding ? MIN(T4_HOME_RATE, rate) : rate) * dt;
    const float model_step = rate * dt;
    for (int k = 0; k < 4; k++) {
        _t4_theta_cmd[k] = constrain_float(_t4_theta_cmd[k] + constrain_float(_t4_target[k] - _t4_theta_cmd[k], -step, step),
                                           -T4_TILT_MAX, T4_TILT_MAX);
        // servo model: where the pod is by now (no feedback wired yet: the VH5 FB pin could replace this)
        _t4_theta_model[k] += constrain_float(_t4_theta_cmd[k] - _t4_theta_model[k], -model_step, model_step);
        SRV_Channels::set_output_scaled(SRV_Channel::Function(SRV_Channel::k_scripting1 + k),
                                        degrees(_t4_theta_cmd[k]) * 100.0f);
    }
}
