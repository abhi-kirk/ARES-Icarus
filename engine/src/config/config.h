#pragma once

#include <string>

#include "dynamics/constants.h"

namespace icarus {

struct PIDConfig {
    // Vertical inner loop: velocity -> force
    double kp_v_vel, ki_v_vel, kd_v_vel;

    // Vertical outer loop: altitude -> ref_vel
    double kp_v_pos, ki_v_pos, kd_v_pos;

    // Horizontal inner loop: velocity -> force (same gains for x and y)
    double kp_h_vel, ki_h_vel, kd_h_vel;

    // Horizontal outer loop: position error -> ref_vel (same gains for x and y)
    double kp_h_pos, ki_h_pos, kd_h_pos;
};

struct SimConfig {
    double timestep_inner;
    double timestep_outer;
    double timestep_inner_h;
    double timestep_outer_h;


    double max_ref_accel_v;
    double max_ref_accel_h;

    double initial_px;
    double initial_py;
    double initial_pz;

    double initial_vx;
    double initial_vy;
    double initial_vz;

    double initial_fuel;

    double wind_constant_x;
    double wind_constant_y;
    double gust_magnitude;
    double gust_frequency;

    double pad_initial_x;
    double pad_initial_y;
    double pad_drift_vx;
    double pad_drift_vy;

    // Actuator bounds on the assembled thrust vector [Fx, Fy, Fz].
    // thrust_min / thrust_max are newtons. pointing_cone_deg is the max
    // tilt from vertical (90 means the cone does not cut).
    double thrust_min = 0.0;
    double thrust_max = 25000.0;
    double pointing_cone_deg = 90.0;

    // Approach corridor from the pad: horizontal range may sit no farther
    // than height * tan(glide_cone_deg). 90 means guidance ignores the wall.
    // glide_pull is extra inward ref velocity (m/s) per meter outside the wall.
    double glide_cone_deg = 90.0;
    double glide_pull = 0.5;

    // Engine response. thrust_tau is the first-order lag time (s); 0 means
    // the force jumps with the command. thrust_slew is an optional hard
    // rate limit in N/s; 0 means no extra slew cap beyond the lag.
    double thrust_tau = 0.0;
    double thrust_slew = 0.0;

    // Exhaust speed, m/s. Fuel flow is thrust / exhaust_speed.
    // 5000 m/s keeps the hopper at 5 kg/s when thrust is 25,000 N.
    double exhaust_speed = EXHAUST_SPEED;

    // Multiplier on the quadratic drag law. 1 is the historical plant.
    // 0 is vacuum. Wind is a separate field.
    double drag_scale = 1.0;

    // Angle-of-attack drag and lift. Off keeps the historical drag, which
    // does not care which way the nose points. The ship turns this on.
    bool aero = false;

    // Integral of sqrt(rho) * v^3 the shield can take. 0 skips the check.
    double shield_capacity = 0.0;

    // Surface gravity, m/s^2. 9.81 is Earth. 1.62 is the Moon. The thrust
    // band has to be scaled with it or the floor sits above lunar weight.
    // On Earth the plant weakens this with height. The Moon stays constant.
    double gravity = 9.81;

    // False: east, north, up at the pad, and z is altitude.
    // True: position is meters from Earth's center. The ship uses that.
    bool planet_centered = false;

    // 6-DOF plant. When use_6dof is true the stream integrates a quaternion
    // attitude with gimbal TVC; the force PID still sets the ask. Samples
    // still report roll, pitch, and yaw derived from that quaternion.
    bool use_6dof = true;
    double Ixx = 2000.0;
    double Iyy = 2000.0;
    double Izz = 400.0;
    double gimbal_lever = 8.0;
    double gimbal_max_deg = 15.0;
    double attitude_kp = 1.5;
    // 2*sqrt(kp) is critical damping. 0.8 left the flip at a damping ratio
    // of 0.33, so the nose whipped through and rang past the aim.
    double attitude_kd = 2.45;

    // Guidance law for the force ask. "pid" is the cascade. "mpc" is LTV-MPC
    // (Phase 5) that tracks a soft-landing reference with OSQP.
    std::string controller = "mpc";

    // Ship climb from just after separation. The pitch program flies this,
    // not the landing PID. Position is from Earth's center.
    bool ascent = false;

    // Earth entry. The rocket starts near 100 km, nose along its velocity,
    // engine off. Thrust stays off until a brake can still reach a hop the
    // landing laws already fly, then that law takes over. False keeps today's
    // hop. The page does not send this.
    bool entry = false;

    // MPC horizon length (steps) and step size (s). Weights are diagonal
    // costs on position, velocity, and force effort.
    int mpc_horizon = 50;
    double mpc_dt = 0.1;
    double mpc_w_pos = 40.0;
    double mpc_w_vel = 50.0;
    double mpc_w_u = 1.0e-9;
    double mpc_w_terminal = 120.0;

    // Mid-burn fault injection (Slice E1). Applied to plant/actuator only.
    // fault_type: "none" | "thrust_drop" | "gimbal_stuck" | "gimbal_rate" | "cg_shift"
    std::string fault_type = "none";
    double fault_time = 0.0;        // seconds from t_start when fault activates
    double fault_severity = 0.0;    // [0.0, 1.0] dimensionless severity

    // Optional actuator honesty knobs (0 / true preserve legacy defaults).
    double gimbal_rate_max_deg_s = 0.0;  // 0 = unlimited
    bool rcs_cancel_gimbal = true;       // false = do not cancel gimbal torque with RCS
    double rcs_max_torque = 0.0;         // N·m, 0 = unlimited

    // Slice E2: Navigation, sensor corruption, and wind knowledge.
    // nav_mode: "truth" (legacy exact state) | "mekf" (closed-loop on estimate)
    std::string nav_mode = "truth";
    // wind_to_planner: "true" (legacy exact gust) | "mean" (bias only) | "zero"
    std::string wind_to_planner = "true";
    unsigned long sensor_seed = 42UL;

    // IMU noise & bias (1-sigma continuous/discrete per-step defaults tuned for ~0.02 s step).
    double imu_gyro_noise = 0.002;       // rad/s white noise
    double imu_gyro_bias_rw = 0.0001;    // rad/s per sqrt(s) random walk
    double imu_accel_noise = 0.05;       // m/s^2 white noise
    double imu_accel_bias_step = 0.0;    // m/s^2 step bias on body Z at fault_time (0 = off)

    // Altimeter (radar/baro) degradation.
    double alt_dt = 0.1;                 // s between altimeter updates (0.1 s = 10 Hz)
    double alt_noise_m = 0.5;            // m 1-sigma range noise
    double alt_dropout_min_z = 0.0;      // m lower bound of dropout band (0..0 = off)
    double alt_dropout_max_z = 0.0;      // m upper bound of dropout band

    // Horizontal/3D radar-GNSS position aiding so the MEKF stays observable.
    double nav_pos_dt = 0.1;             // s between 3D position updates
    double nav_pos_noise_m = 0.5;        // m 1-sigma per-axis position noise

    bool use_rerun          = false;
    bool rerun_spawn_viewer = false;
    bool rerun_save_rrd     = false;
};

struct Config {
    PIDConfig pid;
    SimConfig simulation;
};

bool load_config(const std::string& filepath, Config& config);

// Same fields as load_config, read from a JSON string. Writes nothing on success,
// so a caller can keep stdout for flight samples.
bool load_config_text(const std::string& text, Config& config);

}  // namespace icarus
