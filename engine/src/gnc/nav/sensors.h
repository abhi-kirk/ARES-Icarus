#pragma once

#include "config/config.h"
#include "dynamics/attitude.h"

#include <algorithm>
#include <cmath>
#include <random>

#include <Eigen/Dense>

namespace icarus {

// One IMU / altimeter / position-aid snapshot. Accel is body-frame specific
// force (thrust + aero) / m, with gravity left out, matching a real IMU.
struct SensorReading {
    Eigen::Vector3d gyro_meas = Eigen::Vector3d::Zero();
    Eigen::Vector3d accel_meas = Eigen::Vector3d::Zero();
    Eigen::Vector3d true_gyro_bias = Eigen::Vector3d::Zero();
    Eigen::Vector3d true_accel_bias = Eigen::Vector3d::Zero();
    bool alt_valid = false;
    bool alt_dropped = false;
    double alt_meas = 0.0;
    bool pos_valid = false;
    Eigen::Vector3d pos_meas = Eigen::Vector3d::Zero();
};

// Deterministic corrupted sensors. Seeded by cfg.sensor_seed so a replay
// of the same case draws the same noise.
class SensorSuite {
public:
    explicit SensorSuite(const SimConfig& cfg)
        : cfg_(cfg),
          rng_(cfg.sensor_seed),
          normal_(0.0, 1.0) {
        gyro_bias_.setZero();
        accel_bias_.setZero();
        next_alt_t_ = 0.0;
        next_pos_t_ = 0.0;
    }

    SensorReading sample(
        double t,
        double dt,
        const Eigen::Vector3d& true_pos,
        const Eigen::Vector3d& true_vel,
        const Quat& true_q,
        const Eigen::Vector3d& true_omega,
        const Eigen::Vector3d& specific_force_body,
        double alt_above_pad,
        bool bias_step_active
    ) {
        (void)true_vel;
        (void)true_q;

        SensorReading out;

        // Gyro bias is a random walk: sigma grows with sqrt(dt).
        const double dt_safe = std::max(0.0, dt);
        gyro_bias_ += cfg_.imu_gyro_bias_rw * std::sqrt(dt_safe) * randn3();
        out.true_gyro_bias = gyro_bias_;
        out.gyro_meas = true_omega + gyro_bias_ + cfg_.imu_gyro_noise * randn3();

        Eigen::Vector3d ab = accel_bias_;
        if (bias_step_active) ab.z() += cfg_.imu_accel_bias_step;
        out.true_accel_bias = ab;
        out.accel_meas = specific_force_body + ab + cfg_.imu_accel_noise * randn3();

        out.alt_valid = false;
        out.alt_dropped = false;
        out.alt_meas = 0.0;
        if (t >= next_alt_t_ - 1e-9) {
            next_alt_t_ += cfg_.alt_dt;
            const bool dropped =
                (cfg_.alt_dropout_max_z > cfg_.alt_dropout_min_z) &&
                (alt_above_pad >= cfg_.alt_dropout_min_z) &&
                (alt_above_pad <= cfg_.alt_dropout_max_z);
            out.alt_dropped = dropped;
            if (!dropped) {
                out.alt_valid = true;
                out.alt_meas = alt_above_pad + cfg_.alt_noise_m * randn();
            }
        }

        out.pos_valid = false;
        out.pos_meas.setZero();
        if (t >= next_pos_t_ - 1e-9) {
            next_pos_t_ += cfg_.nav_pos_dt;
            out.pos_valid = true;
            out.pos_meas = true_pos + cfg_.nav_pos_noise_m * randn3();
        }

        return out;
    }

    // Entry pad-frame handoff starts a new landing clock for the aids.
    void reset_cadence(double t_now) {
        next_alt_t_ = t_now;
        next_pos_t_ = t_now;
    }

private:
    double randn() {
        return normal_(rng_);
    }

    Eigen::Vector3d randn3() {
        return Eigen::Vector3d(randn(), randn(), randn());
    }

    SimConfig cfg_;
    std::mt19937_64 rng_;
    std::normal_distribution<double> normal_;
    Eigen::Vector3d gyro_bias_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d accel_bias_ = Eigen::Vector3d::Zero();
    double next_alt_t_ = 0.0;
    double next_pos_t_ = 0.0;
};

}  // namespace icarus
