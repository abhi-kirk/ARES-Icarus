#pragma once

#include "config/config.h"
#include "dynamics/attitude.h"

#include <algorithm>
#include <cmath>

#include <Eigen/Dense>

namespace icarus {

// 15-error-state multiplicative EKF.
// Nominal state: p, v, q (body to inertial), gyro bias bg, accel bias ba.
// Error state: [dp(0..2), dv(3..5), dtheta(6..8), dbg(9..11), dba(12..14)].
class Mekf {
public:
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    Eigen::Vector3d v = Eigen::Vector3d::Zero();
    Quat q = quat_identity();
    Eigen::Vector3d bg = Eigen::Vector3d::Zero();
    Eigen::Vector3d ba = Eigen::Vector3d::Zero();
    Eigen::Matrix<double, 15, 15> P = Eigen::Matrix<double, 15, 15>::Identity();
    double nis_alt = 0.0;
    double nis_pos = 0.0;

    explicit Mekf(const SimConfig& cfg) : cfg_(cfg) {}

    void init(const Eigen::Vector3d& p0, const Eigen::Vector3d& v0, const Quat& q0) {
        p = p0;
        v = v0;
        q = quat_normalize(q0);
        bg.setZero();
        ba.setZero();
        P.setZero();
        for (int i = 0; i < 3; ++i) {
            P(i, i) = 1.0;                 // pos
            P(3 + i, 3 + i) = 0.25;        // vel
            P(6 + i, 6 + i) = 0.02 * 0.02; // att
            P(9 + i, 9 + i) = 0.005 * 0.005;
            P(12 + i, 12 + i) = 0.05 * 0.05;
        }
        nis_alt = 0.0;
        nis_pos = 0.0;
        ready_ = true;
    }

    bool ready() const {
        return ready_;
    }

    void clear_nis() {
        nis_alt = 0.0;
        nis_pos = 0.0;
    }

    void predict(
        double dt,
        const Eigen::Vector3d& gyro_meas,
        const Eigen::Vector3d& accel_meas,
        double gravity
    ) {
        if (!ready_ || dt <= 0.0) return;

        const Eigen::Vector3d omega = gyro_meas - bg;
        const Eigen::Vector3d a_body = accel_meas - ba;

        double ax_i = 0.0;
        double ay_i = 0.0;
        double az_i = 0.0;
        rotate_body_to_inertial(q, a_body.x(), a_body.y(), a_body.z(), ax_i, ay_i, az_i);
        const Eigen::Vector3d a_i(ax_i, ay_i, az_i - gravity);

        p += v * dt + 0.5 * a_i * dt * dt;
        v += a_i * dt;
        q = quat_normalize(quat_mul(q, small_quat(omega * dt)));

        Eigen::Matrix3d R;
        rotation_body_to_inertial(q, R);

        Eigen::Matrix<double, 15, 15> Fc = Eigen::Matrix<double, 15, 15>::Zero();
        Fc.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
        Fc.block<3, 3>(3, 6) = -R * skew(a_body);
        Fc.block<3, 3>(3, 12) = -R;
        Fc.block<3, 3>(6, 6) = -skew(omega);
        Fc.block<3, 3>(6, 9) = -Eigen::Matrix3d::Identity();

        const Eigen::Matrix<double, 15, 15> F =
            Eigen::Matrix<double, 15, 15>::Identity() + dt * Fc;

        Eigen::Matrix<double, 15, 15> Qd = Eigen::Matrix<double, 15, 15>::Zero();
        const double q_pos = 1e-6 * dt;
        const double q_vel = (cfg_.imu_accel_noise * cfg_.imu_accel_noise) * dt;
        const double q_att = (cfg_.imu_gyro_noise * cfg_.imu_gyro_noise) * dt;
        const double q_bg = (cfg_.imu_gyro_bias_rw * cfg_.imu_gyro_bias_rw) * dt;
        const double q_ba = (1e-4 * 1e-4) * dt;
        for (int i = 0; i < 3; ++i) {
            Qd(i, i) = q_pos;
            Qd(3 + i, 3 + i) = q_vel;
            Qd(6 + i, 6 + i) = q_att;
            Qd(9 + i, 9 + i) = q_bg;
            Qd(12 + i, 12 + i) = q_ba;
        }

        P = F * P * F.transpose() + Qd;
        P = 0.5 * (P + P.transpose());
    }

    void update_alt(double alt_meas, double alt_noise_m) {
        if (!ready_) return;

        const double r = alt_meas - p.z();
        Eigen::Matrix<double, 1, 15> H = Eigen::Matrix<double, 1, 15>::Zero();
        H(0, 2) = 1.0;
        const double R_var = std::max(alt_noise_m * alt_noise_m, 1e-6);
        const double S = P(2, 2) + R_var;
        nis_alt = (r * r) / S;

        const Eigen::Matrix<double, 15, 1> K = P.col(2) / S;
        const Eigen::Matrix<double, 15, 1> dx = K * r;

        const Eigen::Matrix<double, 15, 15> I15 =
            Eigen::Matrix<double, 15, 15>::Identity();
        const Eigen::Matrix<double, 15, 15> I_KH = I15 - K * H;
        P = I_KH * P * I_KH.transpose() + K * R_var * K.transpose();
        P = 0.5 * (P + P.transpose());
        inject(dx);
    }

    void update_pos(const Eigen::Vector3d& pos_meas, double nav_pos_noise_m) {
        if (!ready_) return;

        const Eigen::Vector3d r = pos_meas - p;
        Eigen::Matrix<double, 3, 15> H = Eigen::Matrix<double, 3, 15>::Zero();
        H.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();
        const double R_var = std::max(nav_pos_noise_m * nav_pos_noise_m, 1e-6);
        const Eigen::Matrix3d R_mat = R_var * Eigen::Matrix3d::Identity();
        const Eigen::Matrix3d S = P.block<3, 3>(0, 0) + R_mat;
        const Eigen::Matrix3d S_inv = S.inverse();
        nis_pos = r.transpose() * S_inv * r;

        const Eigen::Matrix<double, 15, 3> K = P.block<15, 3>(0, 0) * S_inv;
        const Eigen::Matrix<double, 15, 1> dx = K * r;

        const Eigen::Matrix<double, 15, 15> I15 =
            Eigen::Matrix<double, 15, 15>::Identity();
        const Eigen::Matrix<double, 15, 15> I_KH = I15 - K * H;
        P = I_KH * P * I_KH.transpose() + K * R_mat * K.transpose();
        P = 0.5 * (P + P.transpose());
        inject(dx);
    }

private:
    static Eigen::Matrix3d skew(const Eigen::Vector3d& v) {
        Eigen::Matrix3d S;
        S << 0.0, -v.z(), v.y(),
             v.z(), 0.0, -v.x(),
             -v.y(), v.x(), 0.0;
        return S;
    }

    static Quat small_quat(const Eigen::Vector3d& dtheta) {
        const double a = dtheta.norm();
        Quat dq;
        if (a < 1e-8) {
            dq.w = 1.0;
            dq.x = 0.5 * dtheta.x();
            dq.y = 0.5 * dtheta.y();
            dq.z = 0.5 * dtheta.z();
            return dq;
        }
        const double half = 0.5 * a;
        const Eigen::Vector3d axis = dtheta / a;
        dq.w = std::cos(half);
        dq.x = axis.x() * std::sin(half);
        dq.y = axis.y() * std::sin(half);
        dq.z = axis.z() * std::sin(half);
        return dq;
    }

    static void rotation_body_to_inertial(Quat q_in, Eigen::Matrix3d& R) {
        double r00 = 0.0;
        double r10 = 0.0;
        double r20 = 0.0;
        rotate_body_to_inertial(q_in, 1.0, 0.0, 0.0, r00, r10, r20);
        double r01 = 0.0;
        double r11 = 0.0;
        double r21 = 0.0;
        rotate_body_to_inertial(q_in, 0.0, 1.0, 0.0, r01, r11, r21);
        double r02 = 0.0;
        double r12 = 0.0;
        double r22 = 0.0;
        rotate_body_to_inertial(q_in, 0.0, 0.0, 1.0, r02, r12, r22);
        R << r00, r01, r02,
             r10, r11, r12,
             r20, r21, r22;
    }

    void inject(const Eigen::Matrix<double, 15, 1>& dx) {
        p += dx.segment<3>(0);
        v += dx.segment<3>(3);
        q = quat_normalize(quat_mul(q, small_quat(dx.segment<3>(6))));
        bg += dx.segment<3>(9);
        ba += dx.segment<3>(12);
    }

    SimConfig cfg_;
    bool ready_ = false;
};

}  // namespace icarus
