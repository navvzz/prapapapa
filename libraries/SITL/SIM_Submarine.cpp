/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  Submarine simulator class
*/

#include "SIM_Submarine.h"
#include <AP_Motors/AP_Motors.h>
#include <AP_Motors/AP_Motors6DOF_Tilt4.h>

#include <stdio.h>

using namespace SITL;

static Thruster vectored_thrusters[] =
{      //       Motor #     Roll Factor     Pitch Factor    Yaw Factor      Throttle Factor     Forward Factor      Lateral Factor
       Thruster(0,          0,              0,              1.0f,           0,                  -1.0f,              1.0f),
       Thruster(1,          0,              0,              -1.0f,          0,                  -1.0f,              -1.0f),
       Thruster(2,          0,              0,              -1.0f,          0,                  1.0f,               1.0f),
       Thruster(3,          0,              0,              1.0f,           0,                  1.0f,               -1.0f),
       Thruster(4,          1.0f,           0,              0,              -1.0f,              0,                  0),
       Thruster(5,          -1.0f,          0,              0,              -1.0f,              0,                  0)
};


static Thruster vectored_6dof_thrusters[] =
{
       //       Motor #     Roll Factor     Pitch Factor    Yaw Factor      Throttle Factor     Forward Factor      Lateral Factor
       Thruster(0,          0,              0,              1.0f,           0,                  -1.0f,              1.0f),
       Thruster(1,          0,              0,              -1.0f,          0,                  -1.0f,              -1.0f),
       Thruster(2,          0,              0,              -1.0f,          0,                  1.0f,               1.0f),
       Thruster(3,          0,              0,              1.0f,           0,                  1.0f,               -1.0f),
       Thruster(4,          1.0f,           -1.0f,          0,              -1.0f,              0,                  0),
       Thruster(5,          -1.0f,          -1.0f,          0,              -1.0f,              0,                  0),
       Thruster(6,          1.0f,           1.0f,           0,              -1.0f,              0,                  0),
       Thruster(7,          -1.0f,          1.0f,           0,              -1.0f,              0,                  0)
};

Submarine::Submarine(const char *frame_str) :
    Aircraft(frame_str),
    frame(NULL)
{
    frame_height = 0.0;
    ground_behavior = GROUND_BEHAVIOR_NONE;

    // default to vectored frame
    thrusters = vectored_thrusters;
    n_thrusters = 6;

    if (strstr(frame_str, "vectored_6dof")) {
        thrusters = vectored_6dof_thrusters;
        n_thrusters = 8;
    }
    if (strstr(frame_str, "jalpari")) {
        // Jalpari MiniROV: thrusters FL FR AL AR on servo 1-4, tilt servos on 9-12.
        // The thruster directions are rebuilt every step from the tilt servo PWM.
        tilt4 = true;
        n_thrusters = 4;
        const char *load = getenv("JALPARI_SIM_LOAD_NM");
        tilt4_load_nm = load ? atof(load) : 0.0f;
        const char *after = getenv("JALPARI_SIM_LOAD_AFTER_S");
        tilt4_load_after_s = after ? atof(after) : 0.0f;
        const char *darm = getenv("JALPARI_SIM_DRAG_ARM_M");
        tilt4_drag_arm_m = darm ? atof(darm) : 0.0f;
    }
    lock_step_scheduled = true;
}

// Jalpari pod i: servo i drives the thruster, servo 8+i (MAIN 9-12) drives its tilt.
// PWM 1500 = flat, 1100 / 1900 = -/+ 90 deg (SERVO9..12_MIN/TRIM/MAX in sub-jalpari.parm).
// Geometry is the frame's own (AP_Motors6DOF_Tilt4.h, FLU, about the CG), turned into the
// factor form this model uses: linear = push direction (FRD), rotational = (r x d) / mount radius.
Thruster Submarine::tilt4_thruster(const struct sitl_input &input, uint8_t i)
{
    using namespace jalpari_tilt4;
    float theta = 0.0f;
    const uint16_t pwm = input.servos[8 + i];
    if (pwm >= 900 && pwm <= 2100) {
        theta = radians(constrain_float((pwm - 1500) / 400.0f, -1.0f, 1.0f) * T4_SERVO_RANGE_DEG);
    }
    // the pod is a real servo: it turns toward the command at T4_SIM_SERVO_RATE (MOT_T4_TILT_RATE default)
    const uint64_t now_us = AP_HAL::micros64();
    const float dt = tilt4_last_us[i] == 0 ? 0.0f : constrain_float((now_us - tilt4_last_us[i]) * 1e-6f, 0.0f, 0.1f);
    tilt4_last_us[i] = now_us;
    if (dt <= 0.0f) {
        tilt4_theta[i] = theta;
    } else {
        tilt4_theta[i] += constrain_float(theta - tilt4_theta[i], -T4_SIM_SERVO_RATE * dt, T4_SIM_SERVO_RATE * dt);
    }
    theta = tilt4_theta[i];
    const float c = cosf(theta), s = sinf(theta);
    // FLU -> FRD: y and z change sign
    const Vector3f d(T4_A[i][0] * c, -T4_A[i][1] * c, -s);
    const Vector3f r(T4_P[i][0], -T4_P[i][1], -T4_P[i][2]);
    const Vector3f tau = (r % d) / frame_property.thruster_mount_radius;
    //              servo  roll    pitch   yaw     throttle(up)  forward  lateral
    return Thruster(i,     tau.x,  tau.y,  tau.z,  -d.z,         d.x,     d.y);
}

// ESC pulse -> T200 thrust (N) from the stand-data table in AP_Motors6DOF_Tilt4.h
float Submarine::tilt4_t200_thrust(int16_t pwm) const
{
    using namespace jalpari_tilt4;
    if (pwm <= 1000 || pwm >= 2000) {
        return 0.0f;
    }
    const float off = pwm - 1500.0f;
    const float *tab = off >= 0.0f ? T4_TABLE_FWD : T4_TABLE_REV;
    const float x = MIN(fabsf(off) / T4_TABLE_STEP_US, float(T4_TABLE_N - 1));
    const int i = MIN(int(x), T4_TABLE_N - 2);
    const float f = tab[i] + (x - i) * (tab[i + 1] - tab[i]);
    return off >= 0.0f ? f : -f;
}

float Submarine::perpendicular_distance_to_rangefinder_surface() const
{
    const float floor_depth = calculate_sea_floor_depth(position);
    return floor_depth - position.z;
}

// calculate rotational and linear accelerations
void Submarine::calculate_forces(const struct sitl_input &input, Vector3f &rot_accel, Vector3f &body_accel)
{
    rot_accel = Vector3f(0,0,0);

    // slight positive buoyancy
    body_accel = dcm.transposed() *  Vector3f(0, 0, -calculate_buoyancy_acceleration());

    for (int i = 0; i < n_thrusters; i++) {
        Thruster t = tilt4 ? tilt4_thruster(input, i) : thrusters[i];
        int16_t pwm = input.servos[t.servo];
        float output = 0;
        // if valid pwm and not in the esc deadzone
        // TODO: extract deadzone from parameters/vehicle code
        if (pwm < 2000 && pwm > 1000 && (pwm < 1475 || pwm > 1525)) {
            output = (pwm - 1500) / 400.0; // range -1~1
        }

        float thrust = output * fabs(output) * frame_property.thrust; // approximate pwm to thrust function using a quadratic curve
        if (tilt4) {
            // Jalpari: the team's T200 stand data (weaker in reverse), the same table the frame code uses
            thrust = tilt4_t200_thrust(pwm);
        }
        body_accel += t.linear * thrust / frame_property.weight;
        rot_accel += t.rotational * thrust * frame_property.thruster_mount_radius / frame_property.moment_of_inertia;
    }

    // Limit movement at the sea floor
    const float floor_depth = calculate_sea_floor_depth(position);
    if (position.z > floor_depth && body_accel.z > -GRAVITY_MSS) {
    	body_accel.z = -GRAVITY_MSS;
    }

    // Calculate linear drag forces
    Vector3f linear_drag_forces;
    calculate_drag_force(velocity_air_bf, frame_property.linear_drag_coefficient, linear_drag_forces);
    // Add forces in body frame accel
    body_accel -= linear_drag_forces / frame_property.weight;

    // Calculate angular drag forces
    // TODO: This results in the wrong units. Fix the math.
    Vector3f angular_drag_torque;
    calculate_angular_drag_torque(gyro, frame_property.angular_drag_coefficient, angular_drag_torque);

    // Calculate torque induced by buoyancy foams on the frame
    Vector3f buoyancy_torque;
    calculate_buoyancy_torque(buoyancy_torque);
    // Add forces in body frame accel
    rot_accel -= angular_drag_torque / frame_property.moment_of_inertia;
    rot_accel += buoyancy_torque / frame_property.moment_of_inertia;
    if (tilt4 && !is_zero(tilt4_load_nm) && AP_HAL::millis() * 1e-3f >= tilt4_load_after_s) {
        // Jalpari test hook: a weight held in the front gripper (nose-down moment, N.m when level).
        // Set with the environment variable JALPARI_SIM_LOAD_NM before starting SITL (0 / unset = none),
        // and JALPARI_SIM_LOAD_AFTER_S to switch it on that many seconds after boot (a sudden pick-up).
        float r, p, y;
        dcm.to_euler(&r, &p, &y);
        rot_accel.y -= tilt4_load_nm * cosf(p) / frame_property.moment_of_inertia;
    }
    if (tilt4 && !is_zero(tilt4_drag_arm_m)) {
        // Jalpari test hook: the water's drag acts this far below the CG (M.3 skids, stand, belly plate) and tips
        // the nose down going forward. NED body: drag -D at (0, 0, +arm) -> moment (arm*D_y, -arm*D_x, 0).
        // Set with the environment variable JALPARI_SIM_DRAG_ARM_M (0 / unset = none).
        rot_accel.x += tilt4_drag_arm_m * linear_drag_forces.y / frame_property.moment_of_inertia;
        rot_accel.y -= tilt4_drag_arm_m * linear_drag_forces.x / frame_property.moment_of_inertia;
    }
    add_shove_forces(rot_accel, body_accel);
}


/**
 * @brief Calculate the torque induced by buoyancy foam
 *
 * @param torque Output torques
 */
void Submarine::calculate_buoyancy_torque(Vector3f &torque)
{
    // Let's assume 2 Liters water displacement at the top, and ~ 2kg of weight at the bottom.
    const Vector3f force_up(0,0,-40); // 40 N upwards
    const Vector3f force_position = dcm.transposed() * Vector3f(0, 0, 0.15); // offset in meters
    torque = force_position % force_up;
}


/**
 * @brief Calculate sea floor depth from submarine position
 *          This creates a non planar floor for rangefinder sensor test
 *          TODO: Create a better sea floor with procedural generatation
 *
 * @param position
 * @return float
 */
float Submarine::calculate_sea_floor_depth(const Vector3d &/*position*/) const
{
    return 50;
}

/**
 * @brief Calculate drag force against body
 *
 * @param velocity Body frame velocity of fluid
 * @param drag_coefficient Drag coefficient of body
 * @param force Output forces
 * $ F_D = rho * v^2 * A * C_D / 2 $
 * rho = water density (kg/m^3), V = velocity (m/s), A = area (m^2), C_D = drag_coefficient
 */
void Submarine::calculate_drag_force(const Vector3f &velocity, const Vector3f &drag_coefficient, Vector3f &force) const
{
    /**
     * @brief It's necessary to keep the velocity orientation from the body frame.
     *     To do so, a mathematical artifice is used to do velocity square but without loosing the direction.
     *  $(|V|/V)*V^2$ = $|V|*V$
     */
    const Vector3f velocity_2(
        fabsf(velocity.x) * velocity.x,
        fabsf(velocity.y) * velocity.y,
        fabsf(velocity.z) * velocity.z
    );

    force = (velocity_2 * water_density) * frame_property.equivalent_sphere_area / 2.0f;
    force *= drag_coefficient;
}

/**
 * @brief Calculate angular drag torque using the equivalente sphere area and assuming a laminar external flow.
 *
 *  $F_D = C_D*A*\rho*V^2/2$
 * where:
 *      $F_D$ is the drag force
 *      $C_D$ is the drag coefficient
 *      $A$ is the surface area in contact with the fluid
 *      $/rho$ is the fluid density (1000kg/m³ for water)
 *      $V$ is the fluid velocity velocity relative to the surface
 *
 * @param angular_velocity Body frame velocity of fluid
 * @param drag_coefficient Rotational drag coefficient of body
 */
void Submarine::calculate_angular_drag_torque(const Vector3f &angular_velocity, const Vector3f &drag_coefficient, Vector3f &torque) const
{
     /**
     * @brief It's necessary to keep the velocity orientation from the body frame.
     *     To do so, a mathematical artifice is used to do velocity square but without loosing the direction.
     *  $(|V|/V)*V^2$ = $|V|*V$
     */
    Vector3f v_2(
        fabsf(angular_velocity.x) * angular_velocity.x,
        fabsf(angular_velocity.y) * angular_velocity.y,
        fabsf(angular_velocity.z) * angular_velocity.z
    );
    Vector3f f_d = v_2 *= drag_coefficient * frame_property.equivalent_sphere_area * 1000 / 2;
    torque = f_d * frame_property.equivalent_sphere_radius;
}


/**
* @brief Calculate buoyancy force of the frame
*
* @return float
*/
float Submarine::calculate_buoyancy_acceleration()
{
    float below_water_level = position.z - frame_property.height/2;

    // Completely above water level
    if (below_water_level < 0) {
        return 0.0f;
    }

    // Completely below water level
    if (below_water_level > frame_property.height/2) {
        return GRAVITY_MSS + sitl->buoyancy / frame_property.mass;
    }

    // bouyant force is proportional to fraction of height in water
    return GRAVITY_MSS + (sitl->buoyancy * below_water_level/frame_property.height) / frame_property.mass;
};

/*
  update the Submarine simulation by one time step
 */
void Submarine::update(const struct sitl_input &input)
{
    // get wind vector setup
    update_wind(input);

    Vector3f rot_accel;

    calculate_forces(input, rot_accel, accel_body);

    update_dynamics(rot_accel);
    update_external_payload(input);

    // update lat/lon/altitude
    update_position();
    time_advance();

    // update magnetic field
    update_mag_field_bf();
}

/*
   return true if we are on the ground
*/
bool Submarine::on_ground() const
{
	return false;
}
