// Contract checks for load_config_text / apply_config. Physics stays in the
// plant; this file only reads the filled Config.

#include "config/config.h"

#include <cmath>
#include <iostream>
#include <string>

namespace {

int g_failed = 0;

void expect(bool ok, const char* name) {
    if (ok) {
        std::cout << "ok  " << name << "\n";
        return;
    }
    std::cerr << "FAIL " << name << "\n";
    g_failed += 1;
}

void expect_near(double got, double want, double tol, const char* name) {
    const bool ok = std::isfinite(got) && std::abs(got - want) <= tol;
    if (!ok) {
        std::cerr << "FAIL " << name << " got " << got << " want " << want << "\n";
        g_failed += 1;
        return;
    }
    std::cout << "ok  " << name << "\n";
}

const char* kRequired = R"({
  "inner_pid_vertical_velocity": {"gains": {"kp": 0.5, "ki": 0.1, "kd": 0.0}},
  "outer_pid_vertical_position": {"gains": {"kp": 0.1, "ki": 0.0, "kd": 0.0}},
  "inner_pid_horizontal_velocity": {"gains": {"kp": 0.1, "ki": 0.0, "kd": 0.0}},
  "outer_pid_horizontal_position": {"gains": {"kp": 0.5, "ki": 0.0, "kd": 0.0}},
  "simulation": {
    "timestep_inner": 0.02,
    "timestep_outer": 0.1,
    "timestep_inner_h": 0.1,
    "timestep_outer_h": 0.3,
    "initial_x_pos": 120.25,
    "initial_y_pos": -80.5,
    "initial_z_pos": 300.75,
    "initial_x_velocity": 8.125,
    "initial_y_velocity": -5.25,
    "initial_z_velocity": -20.5,
    "initial_fuel": 600.5
  }
})";

}  // namespace

int main() {
    using icarus::Config;
    using icarus::load_config_text;

    {
        Config config;
        const bool ok = load_config_text("{", config);
        expect(!ok, "invalid JSON is rejected");
    }

    {
        Config config;
        const bool ok = load_config_text(
            R"({
              "inner_pid_vertical_velocity": {"gains": {"kp": 0.5, "ki": 0.1, "kd": 0.0}},
              "outer_pid_vertical_position": {"gains": {"kp": 0.1, "ki": 0.0, "kd": 0.0}},
              "inner_pid_horizontal_velocity": {"gains": {"kp": 0.1, "ki": 0.0, "kd": 0.0}},
              "outer_pid_horizontal_position": {"gains": {"kp": 0.5, "ki": 0.0, "kd": 0.0}},
              "simulation": {
                "timestep_inner": "fast",
                "timestep_outer": 0.1,
                "timestep_inner_h": 0.1,
                "timestep_outer_h": 0.3,
                "initial_x_pos": 120.0,
                "initial_y_pos": -80.0,
                "initial_z_pos": 300.0,
                "initial_x_velocity": 8.0,
                "initial_y_velocity": -5.0,
                "initial_z_velocity": -20.0,
                "initial_fuel": 600.0
              }
            })",
            config);
        expect(!ok, "a required key with the wrong type is rejected");
    }

    {
        Config config;
        const bool ok = load_config_text(kRequired, config);
        expect(ok, "required keys load");
        expect_near(config.pid.kp_v_vel, 0.5, 0.0, "required kp_v_vel");
        expect_near(config.simulation.timestep_inner, 0.02, 0.0, "timestep_inner keeps 0.02");
        expect_near(config.simulation.initial_px, 120.25, 0.0, "initial_x_pos keeps a fraction");
        expect_near(config.simulation.initial_pz, 300.75, 0.0, "initial_z_pos keeps a fraction");
        expect_near(config.simulation.initial_fuel, 600.5, 0.0, "initial_fuel keeps a fraction");
        expect(config.simulation.controller == "mpc", "missing controller defaults to mpc");
        expect_near(config.simulation.wind_constant_x, 3.0, 0.0, "missing wind_x defaults to 3.0");
        expect_near(config.simulation.wind_constant_y, 1.5, 0.0, "missing wind_y defaults to 1.5");
        expect_near(config.simulation.gust_magnitude, 2.0, 0.0, "missing gust defaults to 2.0");
        expect_near(config.simulation.gust_frequency, 0.2, 0.0, "missing gust frequency defaults to 0.2");
        expect_near(config.simulation.pad_drift_vx, 0.5, 0.0, "missing pad drift x defaults to 0.5");
        expect_near(config.simulation.pad_drift_vy, -0.3, 0.0, "missing pad drift y defaults to -0.3");
        expect_near(config.simulation.max_ref_accel_v, 1.5, 0.0, "missing max_ref_accel_vertical defaults to 1.5");
        expect_near(config.simulation.max_ref_accel_h, 3.0, 0.0, "missing max_ref_accel_horizontal defaults to 3.0");
        expect(!config.simulation.use_rerun, "missing use_rerun defaults to false");
        expect(!config.simulation.rerun_spawn_viewer, "missing rerun_spawn_viewer defaults to false");
        expect(!config.simulation.rerun_save_rrd, "missing rerun_save_rrd defaults to false");
        expect_near(config.simulation.mpc_w_u, 1.0e-9, 0.0, "missing mpc_w_u keeps 1e-9");
        expect_near(config.simulation.attitude_kd, 2.45, 0.0, "missing attitude_kd keeps 2.45");
        expect(config.simulation.fault_type == "none", "missing fault_type defaults to none");
        expect_near(config.simulation.fault_severity, 0.0, 0.0, "missing fault_severity defaults to 0");
        expect_near(config.simulation.alt_dt, 0.1, 0.0, "missing alt_dt defaults to 0.1");
        expect_near(config.simulation.nav_pos_dt, 0.1, 0.0, "missing nav_pos_dt defaults to 0.1");
    }

    {
        Config config;
        const std::string text = R"({
          "inner_pid_vertical_velocity": {"gains": {"kp": 0.5, "ki": 0.1, "kd": 0.0}},
          "outer_pid_vertical_position": {"gains": {"kp": 0.1, "ki": 0.0, "kd": 0.0}},
          "inner_pid_horizontal_velocity": {"gains": {"kp": 0.1, "ki": 0.0, "kd": 0.0}},
          "outer_pid_horizontal_position": {"gains": {"kp": 0.5, "ki": 0.0, "kd": 0.0}},
          "simulation": {
            "timestep_inner": 0.02,
            "timestep_outer": 0.1,
            "timestep_inner_h": 0.1,
            "timestep_outer_h": 0.3,
            "initial_x_pos": 120.0,
            "initial_y_pos": -80.0,
            "initial_z_pos": 300.0,
            "initial_x_velocity": 8.0,
            "initial_y_velocity": -5.0,
            "initial_z_velocity": -20.0,
            "initial_fuel": 600.0,
            "controller": "scvx",
            "fault_type": "thrust_drop",
            "fault_time": -4.5,
            "fault_severity": 1.7,
            "gimbal_rate_max_deg_s": -12.0,
            "rcs_max_torque": -3.0,
            "imu_gyro_noise": -0.2,
            "imu_gyro_bias_rw": -0.01,
            "imu_accel_noise": -1.0,
            "alt_dt": 0.01,
            "alt_noise_m": -0.4,
            "alt_dropout_min_z": -8.0,
            "alt_dropout_max_z": -2.0,
            "nav_pos_dt": 1.0e-9,
            "nav_pos_noise_m": -0.5,
            "mpc_w_u": 1.5e-9
          }
        })";
        const bool ok = load_config_text(text, config);
        expect(ok, "optional E1/E2 keys load");
        expect(config.simulation.controller == "scvx", "controller scvx is kept");
        expect(config.simulation.fault_type == "thrust_drop", "fault_type thrust_drop is kept");
        expect_near(config.simulation.fault_time, 0.0, 0.0, "negative fault_time floors to 0");
        expect_near(config.simulation.fault_severity, 1.0, 0.0, "fault_severity clamps to 1");
        expect_near(config.simulation.gimbal_rate_max_deg_s, 0.0, 0.0, "negative gimbal rate floors to 0");
        expect_near(config.simulation.rcs_max_torque, 0.0, 0.0, "negative rcs torque floors to 0");
        expect_near(config.simulation.imu_gyro_noise, 0.0, 0.0, "negative gyro noise floors to 0");
        expect_near(config.simulation.imu_gyro_bias_rw, 0.0, 0.0, "negative gyro bias walk floors to 0");
        expect_near(config.simulation.imu_accel_noise, 0.0, 0.0, "negative accel noise floors to 0");
        expect_near(config.simulation.alt_dt, 0.02, 0.0, "alt_dt below 0.02 floors to 0.02");
        expect_near(config.simulation.alt_noise_m, 0.0, 0.0, "negative alt noise floors to 0");
        expect_near(config.simulation.alt_dropout_min_z, 0.0, 0.0, "negative dropout min floors to 0");
        expect_near(config.simulation.alt_dropout_max_z, 0.0, 0.0, "negative dropout max floors to 0");
        expect_near(config.simulation.nav_pos_dt, 0.1, 0.0, "nav_pos_dt below 1e-6 resets to 0.1");
        expect_near(config.simulation.nav_pos_noise_m, 0.0, 0.0, "negative nav pos noise floors to 0");
        expect_near(config.simulation.mpc_w_u, 1.5e-9, 0.0, "mpc_w_u keeps 1.5e-9");
    }

    {
        Config config;
        const std::string text = R"({
          "inner_pid_vertical_velocity": {"gains": {"kp": 0.5, "ki": 0.1, "kd": 0.0}},
          "outer_pid_vertical_position": {"gains": {"kp": 0.1, "ki": 0.0, "kd": 0.0}},
          "inner_pid_horizontal_velocity": {"gains": {"kp": 0.1, "ki": 0.0, "kd": 0.0}},
          "outer_pid_horizontal_position": {"gains": {"kp": 0.5, "ki": 0.0, "kd": 0.0}},
          "simulation": {
            "timestep_inner": 0.02,
            "timestep_outer": 0.1,
            "timestep_inner_h": 0.1,
            "timestep_outer_h": 0.3,
            "initial_x_pos": 120.0,
            "initial_y_pos": -80.0,
            "initial_z_pos": 300.0,
            "initial_x_velocity": 8.0,
            "initial_y_velocity": -5.0,
            "initial_z_velocity": -20.0,
            "initial_fuel": 600.0,
            "fault_type": "engine_out",
            "fault_severity": -0.4,
            "alt_dt": 0.0,
            "nav_pos_dt": 0.015
          }
        })";
        const bool ok = load_config_text(text, config);
        expect(ok, "unknown fault and tiny alt_dt still load");
        expect(config.simulation.fault_type == "none", "unknown fault_type becomes none");
        expect_near(config.simulation.fault_severity, 0.0, 0.0, "negative fault_severity clamps to 0");
        expect_near(config.simulation.alt_dt, 0.1, 0.0, "alt_dt below 1e-6 resets to 0.1");
        expect_near(config.simulation.nav_pos_dt, 0.02, 0.0, "nav_pos_dt below 0.02 floors to 0.02");
    }

    if (g_failed > 0) {
        std::cerr << g_failed << " failed\n";
        return 1;
    }
    std::cout << "all passed\n";
    return 0;
}
