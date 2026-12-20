#include "gnc/guidance/ltv_mpc.h"

#include "dynamics/air.h"

#include "dynamics/constants.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include <osqp.h>

namespace icarus {

namespace {

// CSC stores one column at a time. Row indices inside a column stay sorted.
void append_csc_entry(
    std::vector<long long>& row_idx,
    std::vector<double>& values,
    int row,
    double value
) {
    row_idx.push_back(static_cast<long long>(row));
    values.push_back(value);
}

// Fixed P pattern (upper triangle). Axes x, y, z stay decoupled in A, B, Q,
// and R, so Pu only couples thrust components that share an axis. Slack
// columns are diagonal. Structural zeros stay in the pattern so later
// osqp_update_P_A calls see the same p and i arrays as osqp_setup.
void build_P_pattern(
    int nU,
    int n_var,
    std::vector<long long>& P_p,
    std::vector<long long>& P_i,
    std::vector<double>& P_x
) {
    P_p.assign(static_cast<size_t>(n_var) + 1, 0);
    P_i.clear();
    P_x.clear();
    for (int col = 0; col < n_var; ++col) {
        P_p[static_cast<size_t>(col)] = static_cast<long long>(P_i.size());
        if (col < nU) {
            for (int row = 0; row <= col; ++row) {
                if ((row % 3) != (col % 3)) continue;
                append_csc_entry(P_i, P_x, row, 0.0);
            }
        } else {
            append_csc_entry(P_i, P_x, col, 0.0);
        }
    }
    P_p[static_cast<size_t>(n_var)] = static_cast<long long>(P_i.size());
}

void fill_P_values(
    int nU,
    int n_glide,
    double w_glide_slack,
    const Eigen::MatrixXd& Pu,
    std::vector<double>& P_x
) {
    size_t k = 0;
    for (int col = 0; col < nU; ++col) {
        for (int row = 0; row <= col; ++row) {
            if ((row % 3) != (col % 3)) continue;
            P_x[k++] = Pu(row, col);
        }
    }
    for (int i = 0; i < n_glide; ++i) {
        P_x[k++] = 2.0 * w_glide_slack;
    }
}

// Fixed A pattern. Thrust box is identity. Pointing rows touch Fx or Fy and
// Fz of the same knot. Soft glide rows for knot k touch every prior thrust
// on axis x (or y) and axis z, because Hx / Hy / Hz only have entries on
// their own axis, plus the matching slack. Slack rows are identity.
void build_A_pattern(
    int N,
    int nU,
    int n_point,
    int n_glide,
    int n_var,
    std::vector<long long>& A_p,
    std::vector<long long>& A_i,
    std::vector<double>& A_x
) {
    A_p.assign(static_cast<size_t>(n_var) + 1, 0);
    A_i.clear();
    A_x.clear();

    const int glide_row0 = nU + n_point;
    const int slack_row0 = glide_row0 + n_glide;

    for (int col = 0; col < nU; ++col) {
        A_p[static_cast<size_t>(col)] = static_cast<long long>(A_i.size());
        append_csc_entry(A_i, A_x, col, 1.0);

        const int knot = col / 3;
        const int axis = col % 3;
        if (n_point > 0) {
            const int prow = nU + knot * 4;
            if (axis == 0) {
                append_csc_entry(A_i, A_x, prow + 0, 1.0);
                append_csc_entry(A_i, A_x, prow + 1, -1.0);
            } else if (axis == 1) {
                append_csc_entry(A_i, A_x, prow + 2, 1.0);
                append_csc_entry(A_i, A_x, prow + 3, -1.0);
            } else {
                append_csc_entry(A_i, A_x, prow + 0, 0.0);
                append_csc_entry(A_i, A_x, prow + 1, 0.0);
                append_csc_entry(A_i, A_x, prow + 2, 0.0);
                append_csc_entry(A_i, A_x, prow + 3, 0.0);
            }
        }
        if (n_glide > 0) {
            for (int later = knot; later < N; ++later) {
                const int grow = glide_row0 + later * 4;
                if (axis == 0) {
                    append_csc_entry(A_i, A_x, grow + 0, 0.0);
                    append_csc_entry(A_i, A_x, grow + 1, 0.0);
                } else if (axis == 1) {
                    append_csc_entry(A_i, A_x, grow + 2, 0.0);
                    append_csc_entry(A_i, A_x, grow + 3, 0.0);
                } else {
                    append_csc_entry(A_i, A_x, grow + 0, 0.0);
                    append_csc_entry(A_i, A_x, grow + 1, 0.0);
                    append_csc_entry(A_i, A_x, grow + 2, 0.0);
                    append_csc_entry(A_i, A_x, grow + 3, 0.0);
                }
            }
        }
    }

    if (n_glide > 0) {
        for (int i = 0; i < n_glide; ++i) {
            const int col = nU + i;
            A_p[static_cast<size_t>(col)] = static_cast<long long>(A_i.size());
            append_csc_entry(A_i, A_x, glide_row0 + i, -1.0);
            append_csc_entry(A_i, A_x, slack_row0 + i, 1.0);
        }
    }
    A_p[static_cast<size_t>(n_var)] = static_cast<long long>(A_i.size());
}

void fill_A_values(
    int N,
    int nU,
    int n_point,
    int n_glide,
    double tan_point,
    double tan_glide,
    const Eigen::MatrixXd& H,
    std::vector<double>& A_x
) {
    const int nx = 6;
    size_t k = 0;
    for (int col = 0; col < nU; ++col) {
        A_x[k++] = 1.0;

        const int knot = col / 3;
        const int axis = col % 3;
        if (n_point > 0) {
            if (axis == 0) {
                A_x[k++] = 1.0;
                A_x[k++] = -1.0;
            } else if (axis == 1) {
                A_x[k++] = 1.0;
                A_x[k++] = -1.0;
            } else {
                A_x[k++] = -tan_point;
                A_x[k++] = -tan_point;
                A_x[k++] = -tan_point;
                A_x[k++] = -tan_point;
            }
        }
        if (n_glide > 0) {
            for (int later = knot; later < N; ++later) {
                const double hx = H(later * nx + 0, col);
                const double hy = H(later * nx + 1, col);
                const double hz = H(later * nx + 2, col);
                if (axis == 0) {
                    A_x[k++] = hx - tan_glide * hz;
                    A_x[k++] = -hx - tan_glide * hz;
                } else if (axis == 1) {
                    A_x[k++] = hy - tan_glide * hz;
                    A_x[k++] = -hy - tan_glide * hz;
                } else {
                    A_x[k++] = hx - tan_glide * hz;
                    A_x[k++] = -hx - tan_glide * hz;
                    A_x[k++] = hy - tan_glide * hz;
                    A_x[k++] = -hy - tan_glide * hz;
                }
            }
        }
    }
    if (n_glide > 0) {
        for (int i = 0; i < n_glide; ++i) {
            A_x[k++] = -1.0;
            A_x[k++] = 1.0;
        }
    }
}

csc wrap_csc(
    int rows,
    int cols,
    std::vector<long long>& col_ptr,
    std::vector<long long>& row_idx,
    std::vector<double>& values
) {
    csc M;
    M.nzmax = static_cast<c_int>(values.size());
    M.m = rows;
    M.n = cols;
    M.p = col_ptr.data();
    M.i = row_idx.data();
    M.x = values.data();
    M.nz = -1;
    return M;
}

}  // namespace

LtvMpc::~LtvMpc() {
    reset_workspace();
}

void LtvMpc::reset_workspace() {
    if (osqp_work_ != nullptr) {
        osqp_cleanup(static_cast<OSQPWorkspace*>(osqp_work_));
        osqp_work_ = nullptr;
    }
    osqp_n_var_ = 0;
    osqp_nA_ = 0;
    P_p_.clear();
    P_i_.clear();
    P_x_.clear();
    A_p_.clear();
    A_i_.clear();
    A_x_.clear();
}

void LtvMpc::configure(
    int horizon,
    double dt,
    double w_pos,
    double w_vel,
    double w_u,
    double w_terminal,
    double thrust_min,
    double thrust_max,
    double pointing_cone_deg,
    double glide_cone_deg,
    double drag_scale,
    double gravity
) {
    reset_workspace();
    horizon_ = std::max(2, horizon);
    dt_ = std::max(0.05, dt);
    w_pos_ = w_pos;
    w_vel_ = w_vel;
    w_u_ = w_u;
    w_terminal_ = w_terminal;
    thrust_min_ = thrust_min;
    thrust_max_ = thrust_max;
    pointing_cone_deg_ = pointing_cone_deg;
    glide_cone_deg_ = glide_cone_deg;
    drag_scale_ = std::max(0.0, drag_scale);
    gravity_ = gravity;
    have_warm_ = false;
    last_U_.resize(0);
}

void LtvMpc::set_reference(const SoftLandReference* reference) {
    reference_ = reference;
}

MpcSolveResult LtvMpc::solve(
    double t,
    const Eigen::Vector3d& state_pos,
    const Eigen::Vector3d& state_vel,
    double mass,
    double pad_x,
    double pad_y,
    double wind_x,
    double wind_y
) {
    MpcSolveResult result;
    result.plan_pos.push_back(state_pos);

    const double m = std::max(mass, 1.0);
    const int N = horizon_;
    const int nx = 6;
    const int nu = 3;
    const int nU = N * nu;
    const int nX = N * nx;

    // Match the plant drag law drag = -0.5 * drag_scale * density * v_rel * |v_rel|
    // with a local linear damping held over the horizon: a_drag ≈ -b (v - w).
    // Density is the value at the current altitude, same as the speed linearization.
    const Eigen::Vector3d v_rel(
        state_vel.x() - wind_x,
        state_vel.y() - wind_y,
        state_vel.z()
    );
    const double speed_rel = v_rel.norm();
    const double density = air_density_ratio(state_pos.z(), gravity_);
    const double b_drag = (0.5 * drag_scale_ * density * speed_rel) / m;
    const double damp = std::max(0.0, 1.0 - b_drag * dt_);

    // Discrete translation model with drag and constant wind:
    //   v+ = damp * v + (dt/m) F + dt * g_vec + (1-damp) * w
    //   p+ = p + dt * v
    Eigen::MatrixXd A = Eigen::MatrixXd::Identity(nx, nx);
    A.block(0, 3, 3, 3) = dt_ * Eigen::Matrix3d::Identity();
    A(3, 3) = damp;
    A(4, 4) = damp;
    A(5, 5) = damp;

    Eigen::MatrixXd B = Eigen::MatrixXd::Zero(nx, nu);
    B.block(0, 0, 3, 3) = (0.5 * dt_ * dt_ / m) * Eigen::Matrix3d::Identity();
    B.block(3, 0, 3, 3) = (dt_ / m) * Eigen::Matrix3d::Identity();

    Eigen::VectorXd c = Eigen::VectorXd::Zero(nx);
    const double wind_push = 1.0 - damp;
    c(0) = 0.5 * dt_ * wind_push * wind_x;
    c(1) = 0.5 * dt_ * wind_push * wind_y;
    c(2) = -0.5 * dt_ * dt_ * gravity_;
    c(3) = wind_push * wind_x;
    c(4) = wind_push * wind_y;
    c(5) = -dt_ * gravity_;

    Eigen::VectorXd x0(nx);
    x0 << state_pos.x() - pad_x,
          state_pos.y() - pad_y,
          state_pos.z(),
          state_vel.x(),
          state_vel.y(),
          state_vel.z();

    Eigen::MatrixXd G = Eigen::MatrixXd::Zero(nX, nx);
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(nX, nU);
    Eigen::VectorXd d = Eigen::VectorXd::Zero(nX);

    Eigen::MatrixXd A_pow = A;
    Eigen::VectorXd d_roll = c;
    for (int k = 0; k < N; ++k) {
        G.block(k * nx, 0, nx, nx) = A_pow;
        d.segment(k * nx, nx) = d_roll;

        Eigen::MatrixXd A_to_u = Eigen::MatrixXd::Identity(nx, nx);
        for (int j = k; j >= 0; --j) {
            H.block(k * nx, j * nu, nx, nu) = A_to_u * B;
            A_to_u = A_to_u * A;
        }

        d_roll = A * d_roll + c;
        A_pow = A * A_pow;
    }

    Eigen::VectorXd Xref = Eigen::VectorXd::Zero(nX);
    Eigen::VectorXd Uref = Eigen::VectorXd::Zero(nU);
    Eigen::VectorXd q_diag = Eigen::VectorXd::Zero(nX);
    Eigen::VectorXd r_diag = Eigen::VectorXd::Zero(nU);

    for (int k = 0; k < N; ++k) {
        const double tk = t + (k + 1) * dt_;
        ReferenceKnot knot;
        if (reference_ != nullptr) {
            knot = reference_->at(tk);
        } else {
            knot.pos = Eigen::Vector3d(pad_x, pad_y, 0.0);
            knot.force = Eigen::Vector3d(0.0, 0.0, m * gravity_);
        }

        Xref.segment(k * nx, nx) << knot.pos.x() - pad_x,
                                    knot.pos.y() - pad_y,
                                    std::max(0.0, knot.pos.z()),
                                    knot.vel.x(),
                                    knot.vel.y(),
                                    knot.vel.z();
        Uref.segment(k * nu, nu) = knot.force;

        const double w_p = (k == N - 1) ? w_terminal_ * w_pos_ : w_pos_;
        const double w_v = (k == N - 1) ? w_terminal_ * w_vel_ : w_vel_;
        // Lateral position is weighted harder than altitude when a glide cone
        // is active, so the QP spends scarce tilt on staying in the funnel.
        const double w_xy = (glide_cone_deg_ < 89.9) ? (2.0 * w_p) : w_p;
        q_diag(k * nx + 0) = w_xy;
        q_diag(k * nx + 1) = w_xy;
        q_diag(k * nx + 2) = w_p;
        q_diag.segment(k * nx + 3, 3).setConstant(w_v);
        r_diag.segment(k * nu, nu).setConstant(w_u_);
    }

    const Eigen::VectorXd affine = G * x0 + d;
    const Eigen::VectorXd bias = affine - Xref;
    // Q and R are diagonal, so scale H by q_diag instead of forming the dense
    // 300 x 300 Q (N = 50) and multiplying H^T Q H.
    Eigen::MatrixXd QH = H;
    for (int r = 0; r < nX; ++r) {
        QH.row(r) *= q_diag(r);
    }
    Eigen::MatrixXd Pu = 2.0 * (H.transpose() * QH);
    for (int i = 0; i < nU; ++i) {
        Pu(i, i) += 2.0 * r_diag(i) + 1e-8;
    }
    Eigen::VectorXd qu = 2.0 * (QH.transpose() * bias) - 2.0 * r_diag.cwiseProduct(Uref);

    // Pointing cone on each control: |Fx|,|Fy| <= tan(point) * Fz (hard).
    const double point_rad = pointing_cone_deg_ * (3.14159265358979323846 / 180.0);
    const double tan_point = (pointing_cone_deg_ >= 89.9) ? 1.0e6 : std::tan(point_rad);
    const int n_point = (pointing_cone_deg_ < 89.9) ? N * 4 : 0;

    // Glide corridor on each predicted state:
    //   |px|,|py| <= tan(glide) * z + pad_radius
    // Soft: A_glide U - s <= b, s >= 0, with a large quadratic penalty on s.
    // pad_radius keeps a finite landing zone so the cone does not collapse to a
    // point at z→0 (which otherwise makes the vehicle climb to regain margin).
    const double glide_rad = glide_cone_deg_ * (3.14159265358979323846 / 180.0);
    const double tan_glide = (glide_cone_deg_ >= 89.9) ? 1.0e6 : std::tan(glide_rad);
    const double pad_radius = 5.0;
    const int n_glide = (glide_cone_deg_ < 89.9) ? N * 4 : 0;
    // Tighter cones get a heavier slack penalty so the corridor binds for real.
    // If the reference itself sits outside the corridor, the ceiling cannot
    // pay for both the stop and the corridor. A heavy penalty then spends the
    // stop on the corridor. Drop it so the solver follows the reference. The
    // position cost still pulls toward that path.
    double ref_outside = 0.0;
    if (n_glide > 0) {
        for (int k = 0; k < N; ++k) {
            const double px = Xref(k * nx + 0);
            const double py = Xref(k * nx + 1);
            const double pz = Xref(k * nx + 2);
            const double allow = tan_glide * std::max(0.0, pz) + pad_radius;
            const double out_x = std::abs(px) - allow;
            const double out_y = std::abs(py) - allow;
            if (out_x > ref_outside) ref_outside = out_x;
            if (out_y > ref_outside) ref_outside = out_y;
        }
    }
    double w_glide_slack = (glide_cone_deg_ < 50.0) ? 1.0e4 : 2.0e3;
    if (ref_outside > 1.0) {
        w_glide_slack = 1.0;
    }

    // Decision vector z = [U; s]. Pointing stays hard on U only.
    const int n_var = nU + n_glide;
    std::vector<c_float> q_vec(static_cast<size_t>(n_var), 0.0);
    for (int i = 0; i < nU; ++i) q_vec[static_cast<size_t>(i)] = qu(i);

    // Rows: thrust bounds (nU) + pointing (n_point) + soft glide (n_glide) + s >= 0 (n_glide).
    const int nA = nU + n_point + n_glide + n_glide;
    std::vector<c_float> l_vec(static_cast<size_t>(nA), -OSQP_INFTY);
    std::vector<c_float> u_vec(static_cast<size_t>(nA), OSQP_INFTY);

    // Thrust box on U.
    for (int k = 0; k < N; ++k) {
        l_vec[static_cast<size_t>(k * nu + 0)] = -thrust_max_;
        u_vec[static_cast<size_t>(k * nu + 0)] = thrust_max_;
        l_vec[static_cast<size_t>(k * nu + 1)] = -thrust_max_;
        u_vec[static_cast<size_t>(k * nu + 1)] = thrust_max_;
        l_vec[static_cast<size_t>(k * nu + 2)] = thrust_min_;
        u_vec[static_cast<size_t>(k * nu + 2)] = thrust_max_;
    }

    int row = nU;
    if (n_point > 0) {
        for (int k = 0; k < N; ++k) {
            u_vec[static_cast<size_t>(row)] = 0.0;
            ++row;
            u_vec[static_cast<size_t>(row)] = 0.0;
            ++row;
            u_vec[static_cast<size_t>(row)] = 0.0;
            ++row;
            u_vec[static_cast<size_t>(row)] = 0.0;
            ++row;
        }
    }

    if (n_glide > 0) {
        for (int k = 0; k < N; ++k) {
            // A_glide U - s <= b  =>  (e_x - tan e_z)^T (affine + H U) - s <= 0
            const int x_row = k * nx + 0;
            const int y_row = k * nx + 1;
            const int z_row = k * nx + 2;
            const double ax = affine(x_row);
            const double ay = affine(y_row);
            const double az = affine(z_row);

            // px - tan*z <= pad_radius  =>  Hx U - tan Hz U - s <= -ax + tan az + pad
            u_vec[static_cast<size_t>(row)] = -ax + tan_glide * az + pad_radius;
            ++row;
            u_vec[static_cast<size_t>(row)] = ax + tan_glide * az + pad_radius;
            ++row;
            u_vec[static_cast<size_t>(row)] = -ay + tan_glide * az + pad_radius;
            ++row;
            u_vec[static_cast<size_t>(row)] = ay + tan_glide * az + pad_radius;
            ++row;
        }

        // s >= 0
        for (int i = 0; i < n_glide; ++i) {
            l_vec[static_cast<size_t>(row)] = 0.0;
            u_vec[static_cast<size_t>(row)] = OSQP_INFTY;
            ++row;
        }
    }

    if (osqp_n_var_ != n_var || osqp_nA_ != nA || P_p_.empty() || A_p_.empty()) {
        reset_workspace();
        build_P_pattern(nU, n_var, P_p_, P_i_, P_x_);
        build_A_pattern(N, nU, n_point, n_glide, n_var, A_p_, A_i_, A_x_);
        osqp_n_var_ = n_var;
        osqp_nA_ = nA;
    }
    fill_P_values(nU, n_glide, w_glide_slack, Pu, P_x_);
    fill_A_values(N, nU, n_point, n_glide, tan_point, tan_glide, H, A_x_);

    OSQPWorkspace* work = static_cast<OSQPWorkspace*>(osqp_work_);
    if (work != nullptr) {
        const c_int update_pa = osqp_update_P_A(
            work,
            P_x_.data(),
            nullptr,
            0,
            A_x_.data(),
            nullptr,
            0
        );
        const c_int update_q = osqp_update_lin_cost(work, q_vec.data());
        const c_int update_b = osqp_update_bounds(work, l_vec.data(), u_vec.data());
        if (update_pa != 0 || update_q != 0 || update_b != 0) {
            reset_workspace();
            build_P_pattern(nU, n_var, P_p_, P_i_, P_x_);
            build_A_pattern(N, nU, n_point, n_glide, n_var, A_p_, A_i_, A_x_);
            osqp_n_var_ = n_var;
            osqp_nA_ = nA;
            fill_P_values(nU, n_glide, w_glide_slack, Pu, P_x_);
            fill_A_values(N, nU, n_point, n_glide, tan_point, tan_glide, H, A_x_);
            work = nullptr;
        }
    }

    if (work == nullptr) {
        csc P_csc = wrap_csc(n_var, n_var, P_p_, P_i_, P_x_);
        csc A_csc = wrap_csc(nA, n_var, A_p_, A_i_, A_x_);

        OSQPData data;
        data.n = n_var;
        data.m = nA;
        data.P = &P_csc;
        data.q = q_vec.data();
        data.A = &A_csc;
        data.l = l_vec.data();
        data.u = u_vec.data();

        OSQPSettings settings;
        osqp_set_default_settings(&settings);
        settings.verbose = 0;
        settings.warm_start = 1;
        settings.max_iter = 4000;
        settings.eps_abs = 1e-5;
        settings.eps_rel = 1e-5;

        c_int setup_status = osqp_setup(&work, &data, &settings);
        if (setup_status != 0 || work == nullptr) {
            if (work != nullptr) {
                osqp_cleanup(work);
            }
            reset_workspace();
            result.force = Uref.segment(0, 3);
            return result;
        }
        osqp_work_ = work;
    }

    // Shift the previous U left by one step and warm-start OSQP (U only; slacks 0).
    std::vector<c_float> warm(static_cast<size_t>(n_var), 0.0);
    if (have_warm_ && last_U_.size() == nU) {
        for (int i = 0; i < nU - nu; ++i) {
            warm[static_cast<size_t>(i)] = last_U_(i + nu);
        }
        for (int i = 0; i < nu; ++i) {
            warm[static_cast<size_t>(nU - nu + i)] = last_U_(nU - nu + i);
        }
    } else {
        for (int i = 0; i < nU; ++i) warm[static_cast<size_t>(i)] = Uref(i);
    }
    osqp_warm_start_x(work, warm.data());

    osqp_solve(work);

    const bool solved =
        work->info->status_val == OSQP_SOLVED ||
        work->info->status_val == OSQP_SOLVED_INACCURATE;

    Eigen::VectorXd U = Uref;
    if (solved && work->solution != nullptr && work->solution->x != nullptr) {
        for (int i = 0; i < nU; ++i) {
            U(i) = work->solution->x[i];
        }
        result.ok = true;
        last_U_ = U;
        have_warm_ = true;
    }

    result.force = U.segment(0, 3);

    Eigen::VectorXd x = x0;
    for (int k = 0; k < N; ++k) {
        Eigen::Vector3d uk = U.segment(k * nu, 3);
        x = A * x + B * uk + c;
        Eigen::Vector3d pos_i(x(0) + pad_x, x(1) + pad_y, std::max(0.0, x(2)));
        result.plan_pos.push_back(pos_i);
        if (x(2) <= 0.0) break;
    }

    return result;
}

}  // namespace icarus
