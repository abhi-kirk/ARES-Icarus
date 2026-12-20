#include "sim/simulator.h"
#ifndef ICARUS_NO_RERUN
#include "sim/logger.h"
#endif
#include "dynamics/aero.h"
#include "dynamics/air.h"
#include "dynamics/attitude.h"
#include "dynamics/constants.h"
#include "dynamics/rocket_6dof.h"
#include "dynamics/state_indices.h"
#include "gnc/control/gimbal_alloc.h"
#include "gnc/control/thrust_lag.h"
#include "gnc/control/thrust_limits.h"
#include "gnc/guidance/ltv_mpc.h"
#include "environment/frames.h"
#include "environment/gravity.h"
#include "environment/heat.h"
#include "gnc/guidance/entry_coast.h"
#include "gnc/guidance/pitch_program.h"
#include "sim/flight_phase.h"
#include "gnc/guidance/scvx_guidance.h"
#include "gnc/guidance/soft_land_reference.h"
#include "gnc/nav/mekf.h"
#include "gnc/nav/sensors.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>

namespace icarus {

namespace {

FlightSample sample_from(
    double t,
    const State& state,
    double fx,
    double fy,
    double fz,
    double pad_x,
    double pad_y,
    double gimbal_x,
    double gimbal_y,
    const MpcSolveResult* plan,
    double gravity,
    bool planet_centered,
    const Eigen::Vector3d& wind,
    bool side_drag,
    double drag_scale,
    double shield_load,
    double shield_capacity,
    double gimbal_travel,
    bool heat_failed
) {
    FlightSample sample;
    sample.t = t;
    sample.x = state[POS_X];
    sample.y = state[POS_Y];
    sample.z = state[POS_Z];
    sample.vx = state[VEL_X];
    sample.vy = state[VEL_Y];
    sample.vz = state[VEL_Z];
    sample.fuel = state[FUEL];
    // In the planet frame z is meters from Earth's center, not the height.
    const double height = altitude_m(
        state[POS_X], state[POS_Y], state[POS_Z], planet_centered
    );
    sample.rho = air_density(height, gravity);
    sample.fx = fx;
    sample.fy = fy;
    sample.fz = fz;
    sample.pad_x = pad_x;
    sample.pad_y = pad_y;
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    const Quat attitude = quat_from_state(state);
    euler_from_quat(attitude, roll, pitch, yaw);
    sample.roll = roll;
    sample.pitch = pitch;
    sample.yaw = yaw;
    sample.qw = attitude.w;
    sample.qx = attitude.x;
    sample.qy = attitude.y;
    sample.qz = attitude.z;
    sample.gimbal_x = gimbal_x;
    sample.gimbal_y = gimbal_y;

    // Stress fields are derived after the step. They do not feed back into
    // guidance, the plant, or the delivered force written above.
    const double v_rel_x = state[VEL_X] - wind.x();
    const double v_rel_y = state[VEL_Y] - wind.y();
    const double v_rel_z = state[VEL_Z] - wind.z();
    const double v_rel = std::sqrt(v_rel_x * v_rel_x + v_rel_y * v_rel_y + v_rel_z * v_rel_z);
    sample.q_pa = dynamic_pressure(height, v_rel, gravity);

    double nose_x = 0.0;
    double nose_y = 0.0;
    double nose_z = 1.0;
    rotate_body_to_inertial(attitude, 0.0, 0.0, 1.0, nose_x, nose_y, nose_z);
    if (v_rel > 1e-6) {
        const double nose_dot_v = (nose_x * v_rel_x + nose_y * v_rel_y + nose_z * v_rel_z) / v_rel;
        sample.alpha_rad = std::acos(std::clamp(nose_dot_v, -1.0, 1.0));
    } else {
        sample.alpha_rad = 0.0;
    }
    sample.q_alpha = sample.q_pa * sample.alpha_rad;

    double drag_x = 0.0;
    double drag_y = 0.0;
    double drag_z = 0.0;
    aero_force(
        state[VEL_X], state[VEL_Y], state[VEL_Z],
        wind.x(), wind.y(), wind.z(),
        height, drag_scale, gravity,
        drag_x, drag_y, drag_z,
        side_drag, nose_x, nose_y, nose_z
    );
    const double nfx = fx + drag_x;
    const double nfy = fy + drag_y;
    const double nfz = fz + drag_z;
    double fb_x = 0.0;
    double fb_y = 0.0;
    double fb_z = 0.0;
    rotate_inertial_to_body(attitude, nfx, nfy, nfz, fb_x, fb_y, fb_z);
    const double mass = std::max(MASS_DRY + std::max(0.0, state[FUEL]), 1.0);
    sample.g_axial = fb_z / (mass * GRAVITY_EARTH);
    sample.g_lateral = std::hypot(fb_x, fb_y) / (mass * GRAVITY_EARTH);
    sample.heat_frac = (shield_capacity > 0.0) ? (shield_load / shield_capacity) : 0.0;
    sample.gimbal_travel = gimbal_travel;
    sample.exceed_heat = heat_failed;

    if (plan != nullptr && !plan->plan_pos.empty()) {
        // plan_pos[0] is "now"; use the first future knot for the marker.
        const size_t idx = plan->plan_pos.size() > 1 ? 1 : 0;
        sample.plan_x = plan->plan_pos[idx].x();
        sample.plan_y = plan->plan_pos[idx].y();
        sample.plan_z = plan->plan_pos[idx].z();
        sample.plan_valid = true;
        sample.plan_trail.clear();
        for (size_t i = idx; i < plan->plan_pos.size(); ++i) {
            sample.plan_trail.push_back(plan->plan_pos[i].x());
            sample.plan_trail.push_back(plan->plan_pos[i].y());
            sample.plan_trail.push_back(plan->plan_pos[i].z());
        }
    }
    return sample;
}

bool should_stop(double t, double time_limit, const std::atomic<bool>* stop) {
    if (stop != nullptr && stop->load()) return true;
    if (time_limit > 0.0 && t >= time_limit) return true;
    return false;
}

void interpolate_touchdown(State& state, const State& prev_state, double& t, double prev_t, double dt) {
    const double y0 = prev_state[POS_Z];
    const double y1 = state[POS_Z];
    const double denom = y0 - y1;
    double alpha = 1.0;
    if (denom > 0.0) alpha = std::clamp(y0 / denom, 0.0, 1.0);

    t = prev_t + alpha * dt;
    same_quaternion_hemisphere(prev_state, state);
    for (int i = 0; i < STATE_SIZE; ++i) {
        state[i] = prev_state[i] + alpha * (state[i] - prev_state[i]);
    }
    state[POS_Z] = 0.0;
    normalize_state_quaternion(state);
}

void delivered_inertial_force(
    double T,
    double dx,
    double dy,
    const State& at,
    double& Fx,
    double& Fy,
    double& Fz
) {
    const double Fx_b = T * std::sin(dy);
    const double Fy_b = T * (-std::sin(dx));
    const double Fz_b = T * std::cos(dx) * std::cos(dy);
    rotate_body_to_inertial(quat_from_state(at), Fx_b, Fy_b, Fz_b, Fx, Fy, Fz);
}

// Wind the planner is allowed to see. The plant still flies the true gust.
Eigen::Vector3d planner_wind(const SimConfig& cfg, const WindModel& wind_model, double t) {
    if (cfg.wind_to_planner == "zero") return Eigen::Vector3d::Zero();
    if (cfg.wind_to_planner == "mean") return Eigen::Vector3d(cfg.wind_constant_x, cfg.wind_constant_y, 0.0);
    return wind_model.wind_velocity(t);
}

// Body-frame specific force (thrust + aero) / m. Gravity is left out, matching an IMU.
Eigen::Vector3d specific_force_body(
    const State& state,
    double fx,
    double fy,
    double fz,
    const Eigen::Vector3d& wind,
    double drag_scale,
    double gravity,
    bool planet_centered,
    bool side_drag
) {
    const Quat attitude = quat_normalize(quat_from_state(state));
    const double height = altitude_m(
        state[POS_X], state[POS_Y], state[POS_Z], planet_centered
    );
    double nose_x = 0.0;
    double nose_y = 0.0;
    double nose_z = 1.0;
    rotate_body_to_inertial(attitude, 0.0, 0.0, 1.0, nose_x, nose_y, nose_z);
    double drag_x = 0.0;
    double drag_y = 0.0;
    double drag_z = 0.0;
    aero_force(
        state[VEL_X], state[VEL_Y], state[VEL_Z],
        wind.x(), wind.y(), wind.z(),
        height, drag_scale, gravity,
        drag_x, drag_y, drag_z,
        side_drag, nose_x, nose_y, nose_z
    );
    double fb_x = 0.0;
    double fb_y = 0.0;
    double fb_z = 0.0;
    rotate_inertial_to_body(attitude, fx + drag_x, fy + drag_y, fz + drag_z, fb_x, fb_y, fb_z);
    const double mass = std::max(MASS_DRY + std::max(0.0, state[FUEL]), 1.0);
    return Eigen::Vector3d(fb_x / mass, fb_y / mass, fb_z / mass);
}

double attitude_error_deg(Quat q_est, Quat q_true) {
    const Quat a = quat_normalize(q_est);
    const Quat b = quat_normalize(q_true);
    double dot = std::abs(a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z);
    dot = std::clamp(dot, 0.0, 1.0);
    return 2.0 * std::acos(dot) * (180.0 / 3.14159265358979323846);
}

// Expected body specific force from the pre-fault command plus drag,
// rotated into the estimated attitude. Residuals compare the IMU to this.
Eigen::Vector3d expected_specific_force(
    const Quat& est_q,
    const State& state,
    double fx,
    double fy,
    double fz,
    const Eigen::Vector3d& wind,
    double drag_scale,
    double gravity,
    bool planet_centered,
    bool side_drag
) {
    const double height = altitude_m(
        state[POS_X], state[POS_Y], state[POS_Z], planet_centered
    );
    double nose_x = 0.0;
    double nose_y = 0.0;
    double nose_z = 1.0;
    rotate_body_to_inertial(est_q, 0.0, 0.0, 1.0, nose_x, nose_y, nose_z);
    double drag_x = 0.0;
    double drag_y = 0.0;
    double drag_z = 0.0;
    aero_force(
        state[VEL_X], state[VEL_Y], state[VEL_Z],
        wind.x(), wind.y(), wind.z(),
        height, drag_scale, gravity,
        drag_x, drag_y, drag_z,
        side_drag, nose_x, nose_y, nose_z
    );
    double fb_x = 0.0;
    double fb_y = 0.0;
    double fb_z = 0.0;
    rotate_inertial_to_body(est_q, fx + drag_x, fy + drag_y, fz + drag_z, fb_x, fb_y, fb_z);
    const double mass = std::max(MASS_DRY + std::max(0.0, state[FUEL]), 1.0);
    return Eigen::Vector3d(fb_x / mass, fb_y / mass, fb_z / mass);
}

void write_nav_state(State& nav_state, const Mekf& mekf, const SensorReading& sensor) {
    nav_state[POS_X] = mekf.p.x();
    nav_state[POS_Y] = mekf.p.y();
    nav_state[POS_Z] = mekf.p.z();
    nav_state[VEL_X] = mekf.v.x();
    nav_state[VEL_Y] = mekf.v.y();
    nav_state[VEL_Z] = mekf.v.z();
    nav_state[QW] = mekf.q.w;
    nav_state[QX] = mekf.q.x;
    nav_state[QY] = mekf.q.y;
    nav_state[QZ] = mekf.q.z;
    const Eigen::Vector3d omega = sensor.gyro_meas - mekf.bg;
    nav_state[WX] = omega.x();
    nav_state[WY] = omega.y();
    nav_state[WZ] = omega.z();
}

void fill_nav_sample(
    FlightSample& sample,
    const State& state,
    const Mekf& mekf,
    const SensorReading& sensor,
    double res_ax,
    double res_az
) {
    if (!mekf.ready()) return;
    const Eigen::Vector3d p_true(state[POS_X], state[POS_Y], state[POS_Z]);
    const Eigen::Vector3d v_true(state[VEL_X], state[VEL_Y], state[VEL_Z]);
    sample.est_pos_err = (mekf.p - p_true).norm();
    sample.est_vel_err = (mekf.v - v_true).norm();
    sample.est_att_err_deg = attitude_error_deg(mekf.q, quat_from_state(state));
    sample.nis_alt = mekf.nis_alt;
    sample.nis_pos = mekf.nis_pos;
    sample.res_ax = res_ax;
    sample.res_az = res_az;
    sample.alt_dropped = sensor.alt_dropped;
}

}  // namespace

void Simulator::run(
    State& state,
    double t_start,
    const SimConfig& cfg,
    CascadeGuidance& guidance,
    HorizontalGuidance& guidance_h,
    Controller& vel_ctrl,
    Controller& vel_ctrl_h_x,
    Controller& vel_ctrl_h_y,
    const DynamicsFunction& dynamics,
    const WindModel& wind_model,
    const LandingPad& landing_pad,
    Logger* logger,
    const std::atomic<bool>* stop,
    const SampleEmit* emit,
    double time_limit
) {
    double t  = t_start;
    double dt_inner_v = cfg.timestep_inner;
    double dt_inner_h = cfg.timestep_inner_h;

    double ratio = dt_inner_h / dt_inner_v;
    int inner_loop_divider = std::max(1, static_cast<int>(std::lround(ratio)));
    int sim_counter = 0;

    Eigen::Vector2d ref_vel_xy = Eigen::Vector2d::Zero();
    double Fx_cmd = vel_ctrl_h_x.compute(state[VEL_X], 0.0);
    double Fy_cmd = vel_ctrl_h_y.compute(state[VEL_Y], 0.0);
    const double gravity = cfg.gravity;
    double Fz_cmd = (MASS_DRY + state[FUEL]) * gravity;

    // Lagged force command from the PID / MPC. On the 6-DOF plant this is the
    // ask that becomes thrust + gimbal; samples may show delivered force instead.
    double Fx_act = 0.0;
    double Fy_act = 0.0;
    double Fz_act = Fz_cmd;

    double gimbal_x = 0.0;
    double gimbal_y = 0.0;
    double gimbal_travel = 0.0;
    double prev_gimbal_x = 0.0;
    double prev_gimbal_y = 0.0;
    const double gimbal_max_rad = cfg.gimbal_max_deg * (3.14159265358979323846 / 180.0);
    bool gimbal_latched = false;
    double gimbal_x_latch = 0.0;
    double gimbal_y_latch = 0.0;

    // Attitude PD gains are in N·m per rad / (rad/s). Scale with inertia so
    // a case that changes Ixx still gets a similar natural frequency.
    // Roll and pitch share the transverse inertia. Yaw uses Izz.
    const double tau_kp = cfg.attitude_kp * cfg.Ixx;
    const double tau_kd = cfg.attitude_kd * cfg.Ixx;
    const double tau_kp_z = cfg.attitude_kp * cfg.Izz;
    const double tau_kd_z = cfg.attitude_kd * cfg.Izz;
    // Holds the last pointing command. With the engine off this stays put
    // and the jets track it. With the engine on it becomes the force direction.
    Quat attitude_cmd = quat_identity();

    const bool use_mpc = (cfg.controller == "mpc");
    const bool use_scvx = (cfg.controller == "scvx");
    // Sensors and the MEKF run in both nav modes so residuals always stream.
    // Controllers read the estimate only when nav_mode is "mekf".
    SensorSuite sensors(cfg);
    SensorReading last_sensor;
    Mekf mekf(cfg);
    double last_res_ax = 0.0;
    double last_res_az = 0.0;
    bool nav_predicted = false;
    SoftLandReference soft_ref;
    LtvMpc mpc;
    MpcSolveResult last_plan;
    int mpc_divider = 1;
    if (use_mpc) {
        Eigen::Vector2d pad0 = landing_pad.pad_position(t);
        const double mass0 = MASS_DRY + state[FUEL];
        // Rebuild the soft-land reference from the live state at every MPC
        // tick. A once-built open-loop profile goes stale under wind and then
        // commands a post-skim climb (MC hard landings at |vz| >> 2 m/s).
        soft_ref.build(
            t,
            Eigen::Vector3d(state[POS_X], state[POS_Y], state[POS_Z]),
            Eigen::Vector3d(state[VEL_X], state[VEL_Y], state[VEL_Z]),
            mass0,
            cfg.thrust_min,
            cfg.thrust_max,
            cfg.pointing_cone_deg,
            cfg.mpc_dt,
            pad0[0],
            pad0[1],
            gravity
        );
        mpc.configure(
            cfg.mpc_horizon,
            cfg.mpc_dt,
            cfg.mpc_w_pos,
            cfg.mpc_w_vel,
            cfg.mpc_w_u,
            cfg.mpc_w_terminal,
            cfg.thrust_min,
            cfg.thrust_max,
            cfg.pointing_cone_deg,
            cfg.glide_cone_deg,
            cfg.drag_scale,
            gravity
        );
        mpc.set_reference(&soft_ref);
        mpc_divider = std::max(1, static_cast<int>(std::lround(cfg.mpc_dt / dt_inner_v)));

        // An entry coast is not a landing problem. The first solve waits
        // until the brake has put the rocket on a hop these laws already fly.
        if (!cfg.entry && !cfg.ascent) {
            Eigen::Vector3d wind0 = planner_wind(cfg, wind_model, t);
            last_plan = mpc.solve(
                t,
                Eigen::Vector3d(state[POS_X], state[POS_Y], state[POS_Z]),
                Eigen::Vector3d(state[VEL_X], state[VEL_Y], state[VEL_Z]),
                mass0,
                pad0[0],
                pad0[1],
                wind0.x(),
                wind0.y()
            );
            Fx_cmd = last_plan.force.x();
            Fy_cmd = last_plan.force.y();
            Fz_cmd = last_plan.force.z();
            Fx_act = Fx_cmd;
            Fy_act = Fy_cmd;
            Fz_act = Fz_cmd;
        }
    }

    ScvxGuidance scvx;
    bool scvx_refined = false;
    bool scvx_late = false;
    if (use_scvx) {
        scvx.configure(
            cfg.thrust_min,
            cfg.thrust_max,
            cfg.pointing_cone_deg,
            cfg.gimbal_max_deg,
            cfg.glide_cone_deg,
            cfg.drag_scale,
            gravity
        );
        if (!cfg.entry && !cfg.ascent) {
            Eigen::Vector2d pad0 = landing_pad.pad_position(t);
            Eigen::Vector3d wind0 = planner_wind(cfg, wind_model, t);
            last_plan = scvx.solve(
                t,
                Eigen::Vector3d(state[POS_X], state[POS_Y], state[POS_Z]),
                Eigen::Vector3d(state[VEL_X], state[VEL_Y], state[VEL_Z]),
                MASS_DRY + state[FUEL],
                pad0[0],
                pad0[1],
                wind0.x(),
                wind0.y()
            );
            const Eigen::Vector3d f0 = scvx.force_at(t);
            Fx_cmd = f0.x();
            Fy_cmd = f0.y();
            Fz_cmd = f0.z();
            Fx_act = Fx_cmd;
            Fy_act = Fy_cmd;
            Fz_act = Fz_cmd;
        }
        // The first plan is the divert. One more look happens once the
        // rocket is low. Looking every few seconds was starting the divert
        // over, so the tank ran dry before the rocket was down.
    }

    EntryPhase entry_phase = EntryPhase::Land;
    double entry_check_age = 0.0;
    bool ascent_inserted = false;
    bool planet_frame = cfg.planet_centered;
    double shield_load = 0.0;
    bool heat_failed = false;
    bool below_surface = false;
    if (cfg.entry) {
        const double speed0 = std::hypot(state[VEL_X], std::hypot(state[VEL_Y], state[VEL_Z]));
        double aim_x = 0.0;
        double aim_y = 0.0;
        double aim_z = 1.0;
        if (speed0 > ENTRY_BELLY_SPEED) {
            entry_phase = EntryPhase::Belly;
            entry_belly_direction(
                state[POS_X], state[POS_Y], state[POS_Z],
                state[VEL_X], state[VEL_Y], state[VEL_Z],
                cfg.planet_centered,
                aim_x, aim_y, aim_z
            );
            std::cerr << "entry belly t=0"
                      << " z=" << altitude_m(state[POS_X], state[POS_Y], state[POS_Z], cfg.planet_centered)
                      << " v=" << speed0
                      << "\n";
        } else {
            entry_phase = EntryPhase::Coast;
            if (speed0 > 1.0) {
                aim_x = state[VEL_X] / speed0;
                aim_y = state[VEL_Y] / speed0;
                aim_z = state[VEL_Z] / speed0;
            }
        }
        if (speed0 > 1.0) {
            const Quat nose = quat_align_body_z(aim_x, aim_y, aim_z, quat_identity());
            quat_write(state, nose);
            attitude_cmd = nose;
        }
        Fx_cmd = 0.0;
        Fy_cmd = 0.0;
        Fz_cmd = 0.0;
        Fx_act = 0.0;
        Fy_act = 0.0;
        Fz_act = 0.0;
    }

    if (cfg.ascent) {
        const PitchAsk ask = pitch_program(t, state, ascent_inserted);
        Fx_cmd = ask.fx;
        Fy_cmd = ask.fy;
        Fz_cmd = ask.fz;
        Fx_act = Fx_cmd;
        Fy_act = Fy_cmd;
        Fz_act = Fz_cmd;
        const double force_len = std::sqrt(Fx_cmd * Fx_cmd + Fy_cmd * Fy_cmd + Fz_cmd * Fz_cmd);
        if (force_len > 1.0) {
            attitude_cmd = quat_align_body_z(
                Fx_cmd / force_len,
                Fy_cmd / force_len,
                Fz_cmd / force_len,
                quat_identity()
            );
            quat_write(state, attitude_cmd);
        }
    }

    auto run_nav = [&](
        double t_now,
        double dt,
        bool do_predict,
        double fx_imu,
        double fy_imu,
        double fz_imu,
        double fx_pre,
        double fy_pre,
        double fz_pre
    ) {
        if (planet_frame || !mekf.ready()) return;
        mekf.clear_nis();
        const bool side_drag_s = cfg.aero || entry_phase == EntryPhase::Belly;
        const Eigen::Vector3d wind_s = wind_model.wind_velocity(t_now);
        const Eigen::Vector3d force_s = specific_force_body(
            state, fx_imu, fy_imu, fz_imu, wind_s,
            cfg.drag_scale, gravity, planet_frame, side_drag_s
        );
        const double alt_s = altitude_m(
            state[POS_X], state[POS_Y], state[POS_Z], planet_frame
        );
        const bool bias_step_active = (t_now >= t_start + cfg.fault_time);
        last_sensor = sensors.sample(
            t_now,
            dt,
            Eigen::Vector3d(state[POS_X], state[POS_Y], state[POS_Z]),
            Eigen::Vector3d(state[VEL_X], state[VEL_Y], state[VEL_Z]),
            quat_from_state(state),
            Eigen::Vector3d(state[WX], state[WY], state[WZ]),
            force_s,
            alt_s,
            bias_step_active
        );
        if (do_predict) {
            mekf.predict(dt, last_sensor.gyro_meas, last_sensor.accel_meas, gravity);
        }
        if (last_sensor.alt_valid) {
            mekf.update_alt(last_sensor.alt_meas, cfg.alt_noise_m);
        }
        if (last_sensor.pos_valid) {
            mekf.update_pos(last_sensor.pos_meas, cfg.nav_pos_noise_m);
        }
        const Eigen::Vector3d expected = expected_specific_force(
            mekf.q, state, fx_pre, fy_pre, fz_pre, wind_s,
            cfg.drag_scale, gravity, planet_frame, side_drag_s
        );
        last_res_ax = last_sensor.accel_meas.x() - expected.x();
        last_res_az = last_sensor.accel_meas.z() - expected.z();
        nav_predicted = true;
    };

    if (!planet_frame) {
        mekf.init(
            Eigen::Vector3d(state[POS_X], state[POS_Y], state[POS_Z]),
            Eigen::Vector3d(state[VEL_X], state[VEL_Y], state[VEL_Z]),
            quat_from_state(state)
        );
        run_nav(t, dt_inner_v, false, Fx_act, Fy_act, Fz_act, Fx_act, Fy_act, Fz_act);
    }

    if (emit != nullptr) {
        Eigen::Vector2d pad0 = landing_pad.pad_position(t);
        Eigen::Vector3d wind0 = wind_model.wind_velocity(t);
        const bool side_drag0 = cfg.aero || entry_phase == EntryPhase::Belly;
        FlightSample sample0 = sample_from(
            t, state, Fx_act, Fy_act, Fz_act, pad0[0], pad0[1], gimbal_x, gimbal_y,
            (use_mpc || use_scvx) ? &last_plan : nullptr, cfg.gravity, planet_frame,
            wind0, side_drag0, cfg.drag_scale, shield_load, cfg.shield_capacity,
            gimbal_travel, heat_failed
        );
        fill_nav_sample(sample0, state, mekf, last_sensor, last_res_ax, last_res_az);
        (*emit)(sample0);
    }

    while (state[POS_Z] > 0.0 && !heat_failed && !below_surface && !should_stop(t, time_limit, stop)) {
        const State  prev_state = state;
        const double prev_t     = t;
        ++sim_counter;

        // Guidance is not told about the fault. The plant and actuator react,
        // and the closed loop has to recover from the delivered state.
        const bool fault_active = (cfg.fault_type != "none") && (t >= t_start + cfg.fault_time);
        const double sev = std::clamp(cfg.fault_severity, 0.0, 1.0);

        Eigen::Vector2d pad_pos = landing_pad.pad_position(t);
        Eigen::Vector2d pad_vel = landing_pad.pad_velocity();

        double ref_vel_z = 0.0;
        bool guide = true;
        bool force_solve = false;
        if (cfg.ascent) {
            guide = false;
            const PitchAsk ask = pitch_program(t, state, ascent_inserted);
            Fx_cmd = ask.fx;
            Fy_cmd = ask.fy;
            Fz_cmd = ask.fz;
        } else if (cfg.entry && entry_phase != EntryPhase::Land) {
            const EntryAsk ask = update_entry(
                entry_phase, entry_check_age, dt_inner_v, t, state, cfg, attitude_cmd
            );
            guide = ask.guide;
            force_solve = ask.force_solve;
            if (planet_frame && entry_phase == EntryPhase::Land) {
                const PadState pad = local_state(
                    state[POS_X], state[POS_Y], state[POS_Z],
                    state[VEL_X], state[VEL_Y], state[VEL_Z]
                );
                state[POS_X] = pad.x;
                state[POS_Y] = pad.y;
                state[POS_Z] = pad.z;
                state[VEL_X] = pad.vx;
                state[VEL_Y] = pad.vy;
                state[VEL_Z] = pad.vz;
                planet_frame = false;
                // The references were seeded at the planet-frame start and
                // then left alone. Seed them from this pad-frame state so
                // the hop does not inherit a sideways command.
                guidance.initialize(state);
                guidance_h.initialize(state, pad_pos, pad_vel);
                mekf.init(
                    Eigen::Vector3d(state[POS_X], state[POS_Y], state[POS_Z]),
                    Eigen::Vector3d(state[VEL_X], state[VEL_Y], state[VEL_Z]),
                    quat_from_state(state)
                );
                sensors.reset_cadence(t);
                nav_predicted = false;
                run_nav(t, dt_inner_v, false, Fx_act, Fy_act, Fz_act, Fx_act, Fy_act, Fz_act);
            }
            if (!guide) {
                Fx_cmd = ask.fx;
                Fy_cmd = ask.fy;
                Fz_cmd = ask.fz;
                attitude_cmd = ask.attitude;
            }
        }

        // Controllers fly the MEKF estimate in "mekf" mode. The plant, the
        // touchdown test, and the streamed truth state stay on `state`.
        State nav_state = state;
        if (cfg.nav_mode == "mekf" && !planet_frame && mekf.ready()) {
            write_nav_state(nav_state, mekf, last_sensor);
        }

        if (guide && use_mpc) {
            if (force_solve || sim_counter % mpc_divider == 0) {
                const double mass = MASS_DRY + state[FUEL];
                soft_ref.build(
                    t,
                    Eigen::Vector3d(nav_state[POS_X], nav_state[POS_Y], nav_state[POS_Z]),
                    Eigen::Vector3d(nav_state[VEL_X], nav_state[VEL_Y], nav_state[VEL_Z]),
                    mass,
                    cfg.thrust_min,
                    cfg.thrust_max,
                    cfg.pointing_cone_deg,
                    cfg.mpc_dt,
                    pad_pos[0],
                    pad_pos[1],
                    gravity
                );
                Eigen::Vector3d wind_now = planner_wind(cfg, wind_model, t);
                last_plan = mpc.solve(
                    t,
                    Eigen::Vector3d(nav_state[POS_X], nav_state[POS_Y], nav_state[POS_Z]),
                    Eigen::Vector3d(nav_state[VEL_X], nav_state[VEL_Y], nav_state[VEL_Z]),
                    mass,
                    pad_pos[0],
                    pad_pos[1],
                    wind_now.x(),
                    wind_now.y()
                );
                Fx_cmd = last_plan.force.x();
                Fy_cmd = last_plan.force.y();
                Fz_cmd = last_plan.force.z();
            }
        } else if (guide && use_scvx) {
            // The point-mass plan arrives slower than the rocket, and on a
            // long lunar burn it is still sliding sideways when the plan
            // goes vertical. One new plan once the divert is mostly done,
            // and one more once the rocket is low, take that speed off.
            // A plan that does not land leaves the burn we already have.
            const bool mid_update = !scvx_refined && nav_state[POS_Z] < 40.0 && nav_state[POS_Z] > 8.0;
            const bool late_update = scvx_refined && !scvx_late && nav_state[POS_Z] < 12.0 && nav_state[POS_Z] > 3.0;
            if (force_solve || mid_update || late_update) {
                if (mid_update) scvx_refined = true;
                if (late_update) scvx_late = true;
                const double mass = MASS_DRY + state[FUEL];
                Eigen::Vector3d wind_now = planner_wind(cfg, wind_model, t);
                last_plan = scvx.solve(
                    t,
                    Eigen::Vector3d(nav_state[POS_X], nav_state[POS_Y], nav_state[POS_Z]),
                    Eigen::Vector3d(nav_state[VEL_X], nav_state[VEL_Y], nav_state[VEL_Z]),
                    mass,
                    pad_pos[0],
                    pad_pos[1],
                    wind_now.x(),
                    wind_now.y()
                );
            }
            const Eigen::Vector3d asked = scvx.force_at(t);
            Fx_cmd = asked.x();
            Fy_cmd = asked.y();
            Fz_cmd = asked.z();
            // Already slow and within a few metres. A last hard brake here
            // climbs the rocket back up, and the sink that follows burns
            // fuel the tracking planner does not spend. Keep a mild descent
            // so the hop finishes in the landing window.
            if (nav_state[POS_Z] < 3.0 && nav_state[VEL_Z] > -1.6 && nav_state[VEL_Z] < 0.4) {
                const double mass_now = MASS_DRY + state[FUEL];
                const double az = Fz_cmd / std::max(mass_now, 1.0) - gravity;
                if (az > -0.4 && Fz_cmd > 1.0) {
                    const double fz_hold = std::max(cfg.thrust_min, mass_now * (gravity - 0.4));
                    if (fz_hold < Fz_cmd) {
                        const double scale = fz_hold / Fz_cmd;
                        Fx_cmd *= scale;
                        Fy_cmd *= scale;
                        Fz_cmd = fz_hold;
                    }
                }
            }
        } else if (guide) {
            ref_vel_z = guidance.compute(nav_state);
            const double feedforward = (MASS_DRY + state[FUEL]) * gravity;
            Fz_cmd = vel_ctrl.compute(nav_state[VEL_Z], ref_vel_z, feedforward);

            if (sim_counter % inner_loop_divider == 0) {
                ref_vel_xy = guidance_h.compute(nav_state, pad_pos, pad_vel);
                Fx_cmd = vel_ctrl_h_x.compute(nav_state[VEL_X], ref_vel_xy[0]);
                Fy_cmd = vel_ctrl_h_y.compute(nav_state[VEL_Y], ref_vel_xy[1]);
            }
            prefer_vertical_thrust(
                Fx_cmd, Fy_cmd, Fz_cmd,
                cfg.thrust_max,
                cfg.pointing_cone_deg
            );
        }

        // The pointing cone measures tilt from pad-up. An ascent force is
        // already the pitch program's vector, in the planet frame.
        if (!cfg.ascent) {
            apply_thrust_limits(
                Fx_cmd, Fy_cmd, Fz_cmd,
                cfg.thrust_min,
                cfg.thrust_max,
                cfg.pointing_cone_deg
            );
        }
        apply_thrust_lag(
            Fx_act, Fy_act, Fz_act,
            Fx_cmd, Fy_cmd, Fz_cmd,
            dt_inner_v,
            cfg.thrust_tau,
            cfg.thrust_slew
        );

        // Prefault lagged command. Residuals compare the IMU to this ask,
        // so a thrust_drop shows up as a sharp negative body-Z residual.
        const double Fx_act_prefault = Fx_act;
        const double Fy_act_prefault = Fy_act;
        const double Fz_act_prefault = Fz_act;

        // Partial cluster flameout: cap delivered thrust after the lag.
        // Severity is capped at 0.9 so a test can model 10% to 90% ceiling loss
        // without driving the remaining thrust to zero. Guidance still sees
        // the original cfg.thrust_max.
        if (fault_active && cfg.fault_type == "thrust_drop") {
            const double thrust_max_eff = cfg.thrust_max * (1.0 - std::min(sev, 0.9));
            const double mag = std::hypot(Fx_act, Fy_act, Fz_act);
            if (mag > thrust_max_eff && mag > 0.0) {
                const double scale = thrust_max_eff / mag;
                Fx_act *= scale;
                Fy_act *= scale;
                Fz_act *= scale;
            }
        }

        // Dynamics also drop thrust at empty, but the gimbal torque cancel
        // is computed here, so the command has to die here too.
        if (state[FUEL] <= 0.0) {
            Fx_act = 0.0;
            Fy_act = 0.0;
            Fz_act = 0.0;
        }

        // Coast and the flip keep the engine off. A thrust floor would
        // otherwise light it the moment the command is empty.
        if (cfg.entry && (
                entry_phase == EntryPhase::Belly ||
                entry_phase == EntryPhase::Coast ||
                entry_phase == EntryPhase::Flip
            )) {
            Fx_cmd = 0.0;
            Fy_cmd = 0.0;
            Fz_cmd = 0.0;
            Fx_act = 0.0;
            Fy_act = 0.0;
            Fz_act = 0.0;
        }

        Eigen::Vector3d wind_speeds = wind_model.wind_velocity(t);
        double Fx_log = Fx_act;
        double Fy_log = Fy_act;
        double Fz_log = Fz_act;

        if (cfg.use_6dof) {
            const Quat q_now = quat_normalize(quat_from_state(state));
            const double force_len = std::sqrt(Fx_act * Fx_act + Fy_act * Fy_act + Fz_act * Fz_act);
            // A newton is enough to define a direction. Below that the jets
            // keep the command they already have, which starts upright.
            if (force_len > 1.0) {
                attitude_cmd = quat_align_body_z(
                    Fx_act / force_len,
                    Fy_act / force_len,
                    Fz_act / force_len,
                    q_now
                );
            }

            double Fx_b_des = 0.0;
            double Fy_b_des = 0.0;
            double Fz_b_des = 0.0;
            rotate_inertial_to_body(q_now, Fx_act, Fy_act, Fz_act, Fx_b_des, Fy_b_des, Fz_b_des);
            double T = 0.0;
            allocate_gimbal(Fx_b_des, Fy_b_des, Fz_b_des, gimbal_max_rad, T, gimbal_x, gimbal_y);

            // Stuck gimbal freezes at the first faulted command. Nonzero
            // severity drives gimbal_y to sev * gimbal_max.
            if (fault_active && cfg.fault_type == "gimbal_stuck") {
                if (!gimbal_latched) {
                    gimbal_latched = true;
                    gimbal_x_latch = gimbal_x;
                    gimbal_y_latch = (sev > 0.0)
                        ? std::clamp(sev * gimbal_max_rad, -gimbal_max_rad, gimbal_max_rad)
                        : gimbal_y;
                }
                gimbal_x = gimbal_x_latch;
                gimbal_y = gimbal_y_latch;
            }

            // 0 deg/s keeps the historical unlimited actuator. A gimbal_rate
            // fault slows whatever rate is in force, or 30 deg/s if unlimited.
            double rate_deg_s = cfg.gimbal_rate_max_deg_s;
            if (fault_active && cfg.fault_type == "gimbal_rate") {
                const double base_rate = (rate_deg_s > 0.0) ? rate_deg_s : 30.0;
                rate_deg_s = base_rate * (1.0 - std::min(sev, 0.98));
            }
            if (rate_deg_s > 0.0) {
                const double max_delta =
                    (rate_deg_s * 3.14159265358979323846 / 180.0) * dt_inner_v;
                gimbal_x = std::clamp(gimbal_x, prev_gimbal_x - max_delta, prev_gimbal_x + max_delta);
                gimbal_y = std::clamp(gimbal_y, prev_gimbal_y - max_delta, prev_gimbal_y + max_delta);
            }

            // The gimbal still makes a moment about the CG. Cancel it here so
            // the jet PD tracks only the pointing error, unless the case asks
            // for honest RCS or a stuck/CG fault has taken that cancel away.
            const double Fx_b = T * std::sin(gimbal_y);
            const double Fy_b = T * (-std::sin(gimbal_x));
            double ex = 0.0;
            double ey = 0.0;
            double ez = 0.0;
            attitude_error_body(quat_from_state(nav_state), attitude_cmd, ex, ey, ez);
            // (kp/kd) times the error is the rate this loop settles to. A half
            // turn at the old gains asked for hundreds of degrees per second.
            // Hold that settled rate near 35 deg/s so the flip takes several
            // seconds and the damping can arrive on the aim.
            const double rate_cap = 35.0 * 3.14159265358979323846 / 180.0;
            double max_error = rate_cap;
            if (cfg.attitude_kp > 1e-6) {
                max_error = rate_cap * cfg.attitude_kd / cfg.attitude_kp;
            }
            ex = std::clamp(ex, -max_error, max_error);
            ey = std::clamp(ey, -max_error, max_error);
            ez = std::clamp(ez, -max_error, max_error);
            double tau_x = tau_kp * ex - tau_kd * nav_state[WX];
            double tau_y = tau_kp * ey - tau_kd * nav_state[WY];
            double tau_z = tau_kp_z * ez - tau_kd_z * nav_state[WZ];
            const bool cancel_gimbal =
                cfg.rcs_cancel_gimbal &&
                !(fault_active && (cfg.fault_type == "gimbal_stuck" || cfg.fault_type == "cg_shift"));
            if (cancel_gimbal) {
                tau_x += -cfg.gimbal_lever * Fy_b;
                tau_y += cfg.gimbal_lever * Fx_b;
            }
            if (fault_active && cfg.fault_type == "cg_shift") {
                // 0.5 m max lateral CG shift at sev = 1.0.
                tau_x += (sev * 0.5) * (T * std::cos(gimbal_x) * std::cos(gimbal_y));
            }
            if (cfg.rcs_max_torque > 0.0) {
                tau_x = std::clamp(tau_x, -cfg.rcs_max_torque, cfg.rcs_max_torque);
                tau_y = std::clamp(tau_y, -cfg.rcs_max_torque, cfg.rcs_max_torque);
                tau_z = std::clamp(tau_z, -cfg.rcs_max_torque, cfg.rcs_max_torque);
            }

            ControlInput control(6);
            control << T, gimbal_x, gimbal_y, tau_x, tau_y, tau_z;

            // Side-on drag only while the belly is the commanded attitude.
            // Nose-on matches the old dart drag, so the coast and the brake
            // stay on the law the hop already flies. A tilted nose during
            // the brake adds a force that brake cannot spare.
            const bool side_drag = cfg.aero || entry_phase == EntryPhase::Belly;
            SystemDynamics bound = [&](double time, const State& s) {
                return rocket_dynamics_6dof(
                    time, s, control, wind_speeds,
                    cfg.Ixx, cfg.Iyy, cfg.Izz, cfg.gimbal_lever,
                    cfg.drag_scale, gravity, cfg.exhaust_speed, planet_frame, side_drag
                );
            };
            state = Integrator::rk4_step(bound, t, state, dt_inner_v);
            normalize_state_quaternion(state);

            delivered_inertial_force(
                T, gimbal_x, gimbal_y,
                prev_state,
                Fx_log, Fy_log, Fz_log
            );
            (void)dynamics;
        } else {
            ControlInput control(3);
            control << Fx_act, Fy_act, Fz_act;
            SystemDynamics bound = [&](double time, const State& s) {
                return dynamics(time, s, control, wind_speeds);
            };
            state = Integrator::rk4_step(bound, t, state, dt_inner_v);
            gimbal_x = 0.0;
            gimbal_y = 0.0;
        }

        t += dt_inner_v;

        // Soft contact: near the pad with little vertical speed counts as
        // landed. Miss gate stays tight so a 20 m skim is not scored a success.
        const double miss_pad = std::hypot(
            state[POS_X] - pad_pos[0],
            state[POS_Y] - pad_pos[1]
        );
        const bool soft_contact =
            state[POS_Z] > 0.0 &&
            state[POS_Z] < 2.0 &&
            state[VEL_Z] > -2.0 &&
            state[VEL_Z] < 0.5 &&
            miss_pad < 5.0;
        if (state[POS_Z] <= 0.0 || soft_contact) {
            if (state[POS_Z] > 0.0) {
                state[POS_Z] = 0.0;
                state[VEL_Z] = std::min(0.0, state[VEL_Z]);
            } else {
                interpolate_touchdown(state, prev_state, t, prev_t, dt_inner_v);
            }
        }

        state[FUEL] = std::max(0.0, state[FUEL]);

        const double alt = altitude_m(
            state[POS_X], state[POS_Y], state[POS_Z], planet_frame
        );
        if (planet_frame && alt <= 0.0) {
            below_surface = true;
        }
        if (cfg.shield_capacity > 0.0) {
            const double speed = std::hypot(
                state[VEL_X], std::hypot(state[VEL_Y], state[VEL_Z])
            );
            shield_load += heat_rate(alt, speed, cfg.gravity) * dt_inner_v;
            if (shield_load > cfg.shield_capacity) {
                heat_failed = true;
                std::cerr << "heat shield t=" << t
                          << " load=" << shield_load
                          << " alt=" << alt
                          << " v=" << speed
                          << "\n";
            }
        }

        gimbal_travel += std::abs(gimbal_x - prev_gimbal_x) + std::abs(gimbal_y - prev_gimbal_y);
        prev_gimbal_x = gimbal_x;
        prev_gimbal_y = gimbal_y;

        // Sample, predict, and update after the plant step. Truth mode still
        // runs this so residuals stream; only "mekf" feeds the estimate back.
        run_nav(
            t,
            dt_inner_v,
            nav_predicted,
            Fx_log, Fy_log, Fz_log,
            Fx_act_prefault, Fy_act_prefault, Fz_act_prefault
        );

#ifndef ICARUS_NO_RERUN
        if (logger != nullptr) {
            logger->log(t, state, Fx_log, Fy_log, Fz_log, pad_pos[0], pad_pos[1], ref_vel_z, guidance.ref_vel_target());
        }
#else
        (void)logger;
        (void)ref_vel_z;
#endif
        if (emit != nullptr) {
            Eigen::Vector2d pad_now = landing_pad.pad_position(t);
            Eigen::Vector3d wind_now = wind_model.wind_velocity(t);
            const bool side_drag = cfg.aero || entry_phase == EntryPhase::Belly;
            FlightSample sample = sample_from(
                t, state, Fx_log, Fy_log, Fz_log, pad_now[0], pad_now[1], gimbal_x, gimbal_y,
                (use_mpc || use_scvx) ? &last_plan : nullptr, cfg.gravity, planet_frame,
                wind_now, side_drag, cfg.drag_scale, shield_load, cfg.shield_capacity,
                gimbal_travel, heat_failed
            );
            fill_nav_sample(sample, state, mekf, last_sensor, last_res_ax, last_res_az);
            (*emit)(sample);
        }
    }
}

}  // namespace icarus
