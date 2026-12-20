#pragma once

#include <atomic>
#include <functional>
#include <vector>

#include "config/config.h"
#include "gnc/control/controller.h"
#include "gnc/guidance/cascade_guidance.h"
#include "gnc/guidance/horizontal_guidance.h"
#include "environment/wind_model.h"
#include "environment/landing_pad.h"
#include "integrator.h"

namespace icarus {

class Logger;

// f(t, state, control inputs, external disturbances) -> state_dot
using DynamicsFunction = std::function<State(double, const State&, const ControlInput&, const Disturbance&)>;

// One row of a landing. The page plays these while the flight is running.
struct FlightSample {
    double t = 0.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double vx = 0.0;
    double vy = 0.0;
    double vz = 0.0;
    double fuel = 0.0;
    // Air density at this altitude, kg/m³. Zero on the Moon.
    double rho = 0.0;
    double fx = 0.0;
    double fy = 0.0;
    double fz = 0.0;
    double pad_x = 0.0;
    double pad_y = 0.0;
    // Attitude / TVC (radians). Stay zero on the 3-DOF plant.
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    // Body-to-inertial quaternion, scalar first. The coast picture follows
    // this through the flip, because pitch folds over during that turn.
    double qw = 1.0;
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double gimbal_x = 0.0;
    double gimbal_y = 0.0;
    // Stress telemetry (derived from integrated state and delivered force).
    double q_pa = 0.0;           // Dynamic pressure 0.5 * rho * v_rel^2 (Pa)
    double alpha_rad = 0.0;      // Angle of attack between body +Z nose and v_rel (rad)
    double q_alpha = 0.0;        // Bending index q_pa * alpha_rad (Pa·rad)
    double g_axial = 0.0;        // Body +Z specific force / GRAVITY_EARTH (g)
    double g_lateral = 0.0;      // Body XY specific force magnitude / GRAVITY_EARTH (g)
    double heat_frac = 0.0;      // shield_load / shield_capacity (0 if capacity <= 0)
    double gimbal_travel = 0.0;  // Cumulative |delta_gx| + |delta_gy| (rad)
    bool exceed_heat = false;    // True once shield_load > shield_capacity
    // Slice E2: MEKF estimation errors & residuals.
    double est_pos_err = 0.0;     // ||p_est - p_true|| (m)
    double est_vel_err = 0.0;     // ||v_est - v_true|| (m/s)
    double est_att_err_deg = 0.0; // attitude angle error (deg)
    double nis_alt = 0.0;         // altimeter NIS (r^2 / S); 0 when not updated
    double nis_pos = 0.0;         // 3D position NIS (r^T S^-1 r); 0 when not updated
    double res_ax = 0.0;          // body-X specific-force residual (m/s^2)
    double res_az = 0.0;          // body-Z specific-force residual (m/s^2)
    bool alt_dropped = false;     // true when altimeter update was dropped out
    // MPC predicted position at this sample (inertial). Valid when plan_valid.
    double plan_x = 0.0;
    double plan_y = 0.0;
    double plan_z = 0.0;
    bool plan_valid = false;
    // Remaining predicted path after this sample (inertial x,y,z triples).
    std::vector<double> plan_trail;
};

using SampleEmit = std::function<void(const FlightSample&)>;

class Simulator {
public:
    // Flies until altitude reaches zero, the stop flag is set, or time_limit
    // is passed. time_limit of 0 means no time cap. logger may be null when the
    // caller only wants samples. emit may be null when the caller only wants the file.
    void run(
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
    );
};

}  // namespace icarus
