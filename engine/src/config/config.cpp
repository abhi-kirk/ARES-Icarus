#include "config/config.h"

#include "dynamics/constants.h"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <stdexcept>

#include "json.hpp"

using json = nlohmann::json;

namespace icarus {

bool apply_config(const json& j, Config& config) {
        config.pid.kp_v_vel = j["inner_pid_vertical_velocity"]["gains"]["kp"];
        config.pid.kd_v_vel = j["inner_pid_vertical_velocity"]["gains"]["kd"];
        config.pid.ki_v_vel = j["inner_pid_vertical_velocity"]["gains"]["ki"];

        config.pid.kp_v_pos = j["outer_pid_vertical_position"]["gains"]["kp"];
        config.pid.kd_v_pos = j["outer_pid_vertical_position"]["gains"]["kd"];
        config.pid.ki_v_pos = j["outer_pid_vertical_position"]["gains"]["ki"];

        config.pid.kp_h_vel = j["inner_pid_horizontal_velocity"]["gains"]["kp"];
        config.pid.kd_h_vel = j["inner_pid_horizontal_velocity"]["gains"]["kd"];
        config.pid.ki_h_vel = j["inner_pid_horizontal_velocity"]["gains"]["ki"];

        config.pid.kp_h_pos = j["outer_pid_horizontal_position"]["gains"]["kp"];
        config.pid.kd_h_pos = j["outer_pid_horizontal_position"]["gains"]["kd"];
        config.pid.ki_h_pos = j["outer_pid_horizontal_position"]["gains"]["ki"];

        config.simulation.timestep_inner     = j["simulation"]["timestep_inner"];
        config.simulation.timestep_outer     = j["simulation"]["timestep_outer"];
        config.simulation.timestep_inner_h   = j["simulation"]["timestep_inner_h"];
        config.simulation.timestep_outer_h   = j["simulation"]["timestep_outer_h"];

        config.simulation.initial_px         = j["simulation"]["initial_x_pos"];
        config.simulation.initial_py         = j["simulation"]["initial_y_pos"];
        config.simulation.initial_pz         = j["simulation"]["initial_z_pos"];

        config.simulation.initial_vx         = j["simulation"]["initial_x_velocity"];
        config.simulation.initial_vy         = j["simulation"]["initial_y_velocity"];
        config.simulation.initial_vz         = j["simulation"]["initial_z_velocity"];

        config.simulation.pad_initial_x      = j["simulation"].value("initial_pad_x_pos", 0.0);
        config.simulation.pad_initial_y      = j["simulation"].value("initial_pad_y_pos", 0.0);
        config.simulation.pad_drift_vx       = j["simulation"].value("initial_pad_x_velocity", 0.0);
        config.simulation.pad_drift_vy       = j["simulation"].value("initial_pad_y_velocity", 0.0);

        config.simulation.wind_constant_x    = j["simulation"].value("wind_x_velocity", 0.0);
        config.simulation.wind_constant_y    = j["simulation"].value("wind_y_velocity", 0.0);
        config.simulation.gust_magnitude     = j["simulation"].value("gust_magnitude", 0.0);
        config.simulation.gust_frequency     = j["simulation"].value("gust_frequency", 0.0);

        config.simulation.max_ref_accel_v      = j["simulation"].value("max_ref_accel_vertical", 2.0);
        config.simulation.max_ref_accel_h      = j["simulation"].value("max_ref_accel_horizontal", 2.0);

        config.simulation.initial_fuel       = j["simulation"]["initial_fuel"];

        // Defaults match the old open limits so a case that omits these
        // fields still flies the Phase 2 landing.
        config.simulation.thrust_min         = j["simulation"].value("thrust_min", 0.0);
        config.simulation.thrust_max         = j["simulation"].value("thrust_max", 25000.0);
        config.simulation.pointing_cone_deg  = j["simulation"].value("pointing_cone_deg", 90.0);
        config.simulation.glide_cone_deg     = j["simulation"].value("glide_cone_deg", 90.0);
        config.simulation.glide_pull         = j["simulation"].value("glide_pull", 0.5);
        config.simulation.thrust_tau         = j["simulation"].value("thrust_tau", 0.0);
        config.simulation.thrust_slew        = j["simulation"].value("thrust_slew", 0.0);
        config.simulation.exhaust_speed      = j["simulation"].value("exhaust_speed", EXHAUST_SPEED);
        config.simulation.drag_scale         = j["simulation"].value("drag_scale", 1.0);
        config.simulation.aero               = j["simulation"].value("aero", false);
        config.simulation.shield_capacity    = j["simulation"].value("shield_capacity", 0.0);
        config.simulation.gravity            = j["simulation"].value("gravity", 9.81);
        config.simulation.planet_centered    = j["simulation"].value("planet_centered", false);

        config.simulation.use_6dof           = j["simulation"].value("use_6dof", true);
        config.simulation.Ixx                = j["simulation"].value("Ixx", 2000.0);
        config.simulation.Iyy                = j["simulation"].value("Iyy", 2000.0);
        config.simulation.Izz                = j["simulation"].value("Izz", 400.0);
        config.simulation.gimbal_lever       = j["simulation"].value("gimbal_lever", 8.0);
        config.simulation.gimbal_max_deg     = j["simulation"].value("gimbal_max_deg", 15.0);
        config.simulation.attitude_kp        = j["simulation"].value("attitude_kp", 1.5);
        config.simulation.attitude_kd        = j["simulation"].value("attitude_kd", 2.45);

        config.simulation.controller         = j["simulation"].value("controller", std::string("pid"));
        config.simulation.ascent             = j["simulation"].value("ascent", false);
        config.simulation.entry              = j["simulation"].value("entry", false);
        config.simulation.mpc_horizon        = j["simulation"].value("mpc_horizon", 50);
        config.simulation.mpc_dt             = j["simulation"].value("mpc_dt", 0.1);
        config.simulation.mpc_w_pos          = j["simulation"].value("mpc_w_pos", 40.0);
        config.simulation.mpc_w_vel          = j["simulation"].value("mpc_w_vel", 50.0);
        config.simulation.mpc_w_u            = j["simulation"].value("mpc_w_u", 1.0e-9);
        config.simulation.mpc_w_terminal     = j["simulation"].value("mpc_w_terminal", 120.0);

        // Defaults keep a case that omits these fields on the historical plant.
        config.simulation.fault_type = j["simulation"].value("fault_type", std::string("none"));
        if (config.simulation.fault_type != "thrust_drop" &&
            config.simulation.fault_type != "gimbal_stuck" &&
            config.simulation.fault_type != "gimbal_rate" &&
            config.simulation.fault_type != "cg_shift") {
            config.simulation.fault_type = "none";
        }
        config.simulation.fault_time = j["simulation"].value("fault_time", 0.0);
        if (config.simulation.fault_time < 0.0) config.simulation.fault_time = 0.0;
        config.simulation.fault_severity = j["simulation"].value("fault_severity", 0.0);
        config.simulation.fault_severity = std::clamp(config.simulation.fault_severity, 0.0, 1.0);
        config.simulation.gimbal_rate_max_deg_s = j["simulation"].value("gimbal_rate_max_deg_s", 0.0);
        if (config.simulation.gimbal_rate_max_deg_s < 0.0) {
            config.simulation.gimbal_rate_max_deg_s = 0.0;
        }
        config.simulation.rcs_cancel_gimbal = j["simulation"].value("rcs_cancel_gimbal", true);
        config.simulation.rcs_max_torque = j["simulation"].value("rcs_max_torque", 0.0);
        if (config.simulation.rcs_max_torque < 0.0) config.simulation.rcs_max_torque = 0.0;

        config.simulation.use_rerun          = j["simulation"].value("use_rerun", false);
        config.simulation.rerun_spawn_viewer = j["simulation"].value("rerun_spawn_viewer", true);
        config.simulation.rerun_save_rrd     = j["simulation"].value("rerun_save_rrd", true);
        return true;
}

bool load_config(const std::string& filepath, Config& config) {
    try {
        std::ifstream file(filepath);
        if (!file.is_open()) {
            std::cerr << "Error: Could not open config file: " << filepath << std::endl;
            return false;
        }

        json j = json::parse(file);
        if (!apply_config(j, config)) return false;
        std::cout << "Config loaded from: " << filepath << std::endl;
        return true;
    } catch (const json::exception& e) {
        std::cerr << "JSON parsing error: " << e.what() << std::endl;
        return false;
    } catch (const std::exception& e) {
        std::cerr << "Error loading config: " << e.what() << std::endl;
        return false;
    }
}

bool load_config_text(const std::string& text, Config& config) {
    try {
        json j = json::parse(text);
        return apply_config(j, config);
    } catch (const json::exception& e) {
        std::cerr << "JSON parsing error: " << e.what() << std::endl;
        return false;
    } catch (const std::exception& e) {
        std::cerr << "Error loading config: " << e.what() << std::endl;
        return false;
    }
}

}  // namespace icarus
