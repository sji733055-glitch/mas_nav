#include "mas2027_nav_executor/path_executor/mpc/mpc_solver.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

#include <qpOASES.hpp>

namespace mas2027_nav_executor {

MpcSolver::MpcSolver(const MPCConfig& config) : config_(config) {}

void MpcSolver::setConfig(const MPCConfig& config) {
    config_ = config;
}

bool MpcSolver::buildCondensedQP(const State& curr, const std::vector<ReferencePoint>& ref_traj,
    Eigen::MatrixXd& H, Eigen::VectorXd& g, Eigen::VectorXd& lb, Eigen::VectorXd& ub,
    Eigen::MatrixXd& A_con, Eigen::VectorXd& lbA, Eigen::VectorXd& ubA) {
    const int N = config_.horizon;
    if (N <= 0) {
        return false;
    }
    if (static_cast<int>(ref_traj.size()) < N) {
        return false;
    }
    if (!std::isfinite(config_.q_along) || config_.q_along <= 0.0 ||
        !std::isfinite(config_.q_cross) || config_.q_cross <= 0.0) {
        return false;
    }

    // For the global velocity integrator, A=I and B=dt*I. Therefore
    // H_ij = 2*dt^2*sum_{k>=max(i,j)} Q_k + 2*delta_ij*R + eps*I,
    // g_i  = 2*dt*sum_{k>=i} Q_k*(x0-xref_k) - 2*R*uref_i.
    // Suffix sums avoid generic matrix powers and cubic dense products while
    // retaining the same rotated along/cross cost and yaw branch handling.
    const int nU = 3 * N;
    reference_errors_.resize(3, N);
    state_weights_.resize(N);
    double previous_yaw = curr.yaw;
    for (int i = 0; i < N; ++i) {
        previous_yaw += std::atan2(
            std::sin(ref_traj[i].yaw - previous_yaw), std::cos(ref_traj[i].yaw - previous_yaw));
        reference_errors_.col(i) = Eigen::Vector3d(
            curr.x - ref_traj[i].pos.x(), curr.y - ref_traj[i].pos.y(), curr.yaw - previous_yaw);
        const Eigen::Vector2d tangent = ref_traj[i].vel;
        const double tangent_norm = tangent.norm();
        const bool has_useful_tangent = std::isfinite(tangent_norm) && tangent_norm > 0.02;
        const double c =
            has_useful_tangent ? tangent.x() / tangent_norm : std::cos(ref_traj[i].yaw);
        const double s =
            has_useful_tangent ? tangent.y() / tangent_norm : std::sin(ref_traj[i].yaw);
        auto& Q = state_weights_[i];
        Q.setZero();
        Q(0, 0) = config_.q_along * c * c + config_.q_cross * s * s;
        Q(0, 1) = Q(1, 0) = (config_.q_along - config_.q_cross) * c * s;
        Q(1, 1) = config_.q_along * s * s + config_.q_cross * c * c;
        Q(2, 2) = config_.Q.z();
    }
    H.resize(nU, nU);
    g.resize(nU);
    Eigen::Matrix3d suffix_weight = Eigen::Matrix3d::Zero();
    Eigen::Vector3d suffix_error = Eigen::Vector3d::Zero();
    for (int i = N - 1; i >= 0; --i) {
        suffix_weight += state_weights_[i];
        suffix_error.noalias() += state_weights_[i] * reference_errors_.col(i);
        const Eigen::Matrix3d block = (2.0 * config_.dt * config_.dt) * suffix_weight;
        for (int j = 0; j <= i; ++j) {
            H.block<3, 3>(3 * i, 3 * j) = block;
            if (j != i)
                H.block<3, 3>(3 * j, 3 * i) = block.transpose();
        }
        H.block<3, 3>(3 * i, 3 * i).diagonal().array() +=
            2.0 * config_.R.array() + config_.eps_regularization;
        const Eigen::Vector3d command(
            ref_traj[i].vel.x(), ref_traj[i].vel.y(), ref_traj[i].yaw_rate);
        g.segment<3>(3 * i) = 2.0 * (config_.dt * suffix_error - config_.R.cwiseProduct(command));
    }

    // 变量边界（速度约束，map/global 系）
    // Use -1e12 instead of -inf: qpOASES defines INFTY=1e20 internally.
    // IEEE -inf causes NaN in active-set arithmetic.
    lb = Eigen::VectorXd::Constant(nU, -1.0e12);
    ub = Eigen::VectorXd::Constant(nU, 1.0e12);
    for (int i = 0; i < N; ++i) {
        lb(i * 3 + 0) = config_.vx_min;
        ub(i * 3 + 0) = config_.vx_max;
        lb(i * 3 + 1) = config_.vy_min;
        ub(i * 3 + 1) = config_.vy_max;
        lb(i * 3 + 2) = config_.omega_min;
        ub(i * 3 + 2) = config_.omega_max;
    }

    // 加速度约束（可选）：a_min <= (v_k - v_{k-1})/dt <= a_max
    if (!config_.use_acc_constraints) {
        A_con.resize(0, 0);
        lbA.resize(0);
        ubA.resize(0);
        return true;
    }

    const int nC = 3 * N; // 对每个 k 对每个轴各一个差分约束：v_k - v_{k-1}
    A_con = Eigen::MatrixXd::Zero(nC, nU);
    lbA = Eigen::VectorXd::Zero(nC);
    ubA = Eigen::VectorXd::Zero(nC);

    const double last_vx = last_u_global_.x();
    const double last_vy = last_u_global_.y();
    const double last_w = last_u_global_.z();

    // 约束形式：lbA <= A_con * U <= ubA
    // 这里 A_con * U 直接表示 (v_k - v_{k-1})，再用 bounds 限制到 [a_min*dt,
    // a_max*dt]
    for (int k = 0; k < N; ++k) {
        for (int axis = 0; axis < 3; ++axis) {
            const int row = k * 3 + axis;
            const int col_curr = k * 3 + axis;
            A_con(row, col_curr) = 1.0;

            if (k == 0) {
                // v0 - v(-1)
                // v(-1) 使用当前时刻真实全局速度作为已知常数，转移到 bounds：
                // a_min*dt <= v0 - v_curr_global <= a_max*dt
                const double last = (axis == 0 ? last_vx : (axis == 1 ? last_vy : last_w));
                lbA(row) = (axis == 0 ? config_.ax_min
                                      : (axis == 1 ? config_.ay_min : config_.alpha_min)) *
                               config_.dt +
                           last;
                ubA(row) = (axis == 0 ? config_.ax_max
                                      : (axis == 1 ? config_.ay_max : config_.alpha_max)) *
                               config_.dt +
                           last;
            } else {
                const int col_prev = (k - 1) * 3 + axis;
                A_con(row, col_prev) = -1.0;
                lbA(row) = (axis == 0 ? config_.ax_min
                                      : (axis == 1 ? config_.ay_min : config_.alpha_min)) *
                           config_.dt;
                ubA(row) = (axis == 0 ? config_.ax_max
                                      : (axis == 1 ? config_.ay_max : config_.alpha_max)) *
                           config_.dt;
            }
        }
    }

    return true;
}

bool MpcSolver::solveQP(const Eigen::MatrixXd& H, const Eigen::VectorXd& g,
    const Eigen::VectorXd& lb, const Eigen::VectorXd& ub, const Eigen::MatrixXd& A_con,
    const Eigen::VectorXd& lbA, const Eigen::VectorXd& ubA, Eigen::VectorXd& solution) {
    const int nV = static_cast<int>(g.size());
    const int nC = static_cast<int>(lbA.size());

    auto& H_qp = qp_hessian_;
    H_qp.resize(static_cast<size_t>(nV) * static_cast<size_t>(nV));
    for (int i = 0; i < nV; ++i) {
        for (int j = 0; j < nV; ++j) {
            H_qp[static_cast<size_t>(i) * static_cast<size_t>(nV) + static_cast<size_t>(j)] =
                static_cast<qpOASES::real_t>(H(i, j));
        }
    }

    auto& g_qp = qp_gradient_;
    g_qp.resize(static_cast<size_t>(nV));
    auto& lb_qp = qp_lower_;
    lb_qp.resize(static_cast<size_t>(nV));
    auto& ub_qp = qp_upper_;
    ub_qp.resize(static_cast<size_t>(nV));
    for (int i = 0; i < nV; ++i) {
        g_qp[static_cast<size_t>(i)] = static_cast<qpOASES::real_t>(g(i));
        lb_qp[static_cast<size_t>(i)] = static_cast<qpOASES::real_t>(lb(i));
        ub_qp[static_cast<size_t>(i)] = static_cast<qpOASES::real_t>(ub(i));
    }

    auto& A_qp = qp_constraints_;
    auto& lbA_qp = qp_constraint_lower_;
    auto& ubA_qp = qp_constraint_upper_;

    const qpOASES::real_t* A_ptr = nullptr;
    const qpOASES::real_t* lbA_ptr = nullptr;
    const qpOASES::real_t* ubA_ptr = nullptr;

    if (nC > 0) {
        A_qp.resize(static_cast<size_t>(nC) * static_cast<size_t>(nV));
        for (int i = 0; i < nC; ++i) {
            for (int j = 0; j < nV; ++j) {
                A_qp[static_cast<size_t>(i) * static_cast<size_t>(nV) + static_cast<size_t>(j)] =
                    static_cast<qpOASES::real_t>(A_con(i, j));
            }
        }

        lbA_qp.resize(static_cast<size_t>(nC));
        ubA_qp.resize(static_cast<size_t>(nC));
        for (int i = 0; i < nC; ++i) {
            lbA_qp[static_cast<size_t>(i)] = static_cast<qpOASES::real_t>(lbA(i));
            ubA_qp[static_cast<size_t>(i)] = static_cast<qpOASES::real_t>(ubA(i));
        }

        A_ptr = A_qp.data();
        lbA_ptr = lbA_qp.data();
        ubA_ptr = ubA_qp.data();
    }

    qpOASES::QProblem qp(nV, nC);
    qpOASES::Options options;
    options.setToMPC();
    options.printLevel = qpOASES::PL_NONE;
    qp.setOptions(options);

    qpOASES::int_t nWSR = static_cast<qpOASES::int_t>(config_.max_working_set_recalculations);
    const qpOASES::returnValue ret = qp.init(
        H_qp.data(), g_qp.data(), A_ptr, lb_qp.data(), ub_qp.data(), lbA_ptr, ubA_ptr, nWSR);

    if (ret != qpOASES::SUCCESSFUL_RETURN) {
        if (ret == qpOASES::RET_MAX_NWSR_REACHED) {
            std::cout << "[MpcSolver] qpOASES Max NWSR Reached!" << std::endl;
        } else if (ret == qpOASES::RET_INIT_FAILED_INFEASIBILITY) {
            std::cout << "[MpcSolver] qpOASES Infeasible!" << std::endl;
        } else {
            std::cout << "[MpcSolver] qpOASES Error Code: " << static_cast<int>(ret) << std::endl;
        }
        return false;
    }

    auto& xOpt = qp_solution_;
    xOpt.assign(static_cast<size_t>(nV), 0.0);
    if (qp.getPrimalSolution(xOpt.data()) != qpOASES::SUCCESSFUL_RETURN)
        return false;
    solution.resize(nV);
    for (int i = 0; i < nV; ++i)
        solution[i] = static_cast<double>(xOpt[static_cast<size_t>(i)]);
    return solution.allFinite();
}

bool MpcSolver::optimizeObstacles(
    const State& current, const ObstacleSampler& sampler, Eigen::VectorXd& solution) {
    const auto& params = config_.obstacles;
    if (!params.enable || params.weight == 0.0)
        return true;
    if (!sampler || !std::isfinite(params.weight) || params.weight < 0.0 ||
        !std::isfinite(params.clearance) || params.clearance <= 0.0 ||
        !std::isfinite(params.trust_radius) || params.trust_radius <= 0.0 ||
        params.iterations < 1 || params.iterations > 5)
        return false;
    const int N = config_.horizon, nU = 3 * N;
    const Eigen::Vector2d origin(current.x, current.y);
    auto sample = [&](const Eigen::Vector2d& point, int stage) {
        ObstacleSample result;
        try {
            result = sampler(point, (stage + 1) * config_.dt);
        } catch (...) {
            return ObstacleSample{};
        }
        result.valid =
            result.valid && std::isfinite(result.distance) && result.gradient.allFinite();
        return result;
    };
    auto positions = [&](const Eigen::VectorXd& controls) {
        std::vector<Eigen::Vector2d> result;
        result.reserve(N);
        Eigen::Vector2d point = origin;
        for (int k = 0; k < N; ++k) {
            point += config_.dt * controls.segment<2>(3 * k);
            result.push_back(point);
        }
        return result;
    };
    auto objective = [&](const Eigen::VectorXd& controls, double* soft_cost, double* min_distance) {
        double penalty = 0.0, minimum = std::numeric_limits<double>::infinity();
        const auto points = positions(controls);
        for (int k = 0; k < N; ++k) {
            const auto q = sample(points[k], k);
            if (!q.valid)
                return std::numeric_limits<double>::infinity();
            minimum = std::min(minimum, q.distance);
            const double residual = std::max(0.0, params.clearance - q.distance);
            penalty += params.weight * residual * residual;
        }
        if (soft_cost)
            *soft_cost = penalty;
        if (min_distance)
            *min_distance = minimum;
        return 0.5 * controls.dot(hessian_ * controls) + gradient_.dot(controls) + penalty;
    };
    double best_cost = objective(solution, &last_obstacle_cost_, &last_obstacle_distance_);
    if (!std::isfinite(best_cost))
        return false;
    if (last_obstacle_cost_ <= 1e-12)
        return true;

    for (int iteration = 0; iteration < params.iterations; ++iteration) {
        Eigen::MatrixXd H = hessian_;
        Eigen::VectorXd g = gradient_;
        const auto nominal = positions(solution);
        bool active = false;
        for (int k = 0; k < N; ++k) {
            auto q = sample(nominal[k], k);
            if (!q.valid)
                return false;
            if (q.distance >= params.clearance)
                continue;
            active = true;
            // Signed fields can have a zero gradient at a symmetric obstacle
            // center. Probe both sides before declaring that no useful escape
            // direction is available; ties consistently choose the left side.
            if (q.gradient.norm() < 1e-6) {
                Eigen::Vector2d tangent = nominal[k] - (k ? nominal[k - 1] : origin);
                if (tangent.norm() < 1e-6)
                    tangent = Eigen::Vector2d::UnitX();
                tangent.normalize();
                const Eigen::Vector2d normal(-tangent.y(), tangent.x());
                double improvement = 1e-6;
                for (const Eigen::Vector2d& direction :
                    std::vector<Eigen::Vector2d>{normal, -normal, -tangent, tangent}) {
                    constexpr double probe = 0.10;
                    const auto offset = sample(nominal[k] + probe * direction, k);
                    if (offset.valid && offset.distance - q.distance > improvement) {
                        improvement = offset.distance - q.distance;
                        q.gradient = std::min(2.0, improvement / probe) * direction;
                    }
                }
                if (q.gradient.norm() < 1e-6)
                    return false;
            }
            if (q.gradient.norm() > 2.0)
                q.gradient *= 2.0 / q.gradient.norm();
            Eigen::VectorXd a = Eigen::VectorXd::Zero(nU);
            for (int j = 0; j <= k; ++j)
                a.segment<2>(3 * j) = config_.dt * q.gradient;
            const double b = params.clearance - q.distance + q.gradient.dot(nominal[k] - origin);
            H.noalias() += 2.0 * params.weight * a * a.transpose();
            g.noalias() -= 2.0 * params.weight * b * a;
        }
        if (!active)
            break;
        // A trust region keeps each distance linearization local. The previous
        // feasible trajectory lies inside every new region, so these rows do not
        // turn the obstacle penalty into an infeasible hard collision constraint.
        const int base_rows = constraint_lower_.size();
        Eigen::MatrixXd A = Eigen::MatrixXd::Zero(base_rows + 2 * N, nU);
        Eigen::VectorXd lower(base_rows + 2 * N), upper(base_rows + 2 * N);
        if (base_rows)
            A.topRows(base_rows) = constraints_;
        lower.head(base_rows) = constraint_lower_;
        upper.head(base_rows) = constraint_upper_;
        for (int k = 0; k < N; ++k) {
            for (int axis = 0; axis < 2; ++axis) {
                const int row = base_rows + 2 * k + axis;
                for (int j = 0; j <= k; ++j)
                    A(row, 3 * j + axis) = config_.dt;
                lower[row] = nominal[k][axis] - origin[axis] - params.trust_radius;
                upper[row] = nominal[k][axis] - origin[axis] + params.trust_radius;
            }
        }
        Eigen::VectorXd proposed;
        if (!solveQP(H, g, lower_, upper_, A, lower, upper, proposed))
            return false;
        ++last_obstacle_iterations_;
        bool accepted = false;
        for (double scale : {1.0, 0.5, 0.25, 0.125}) {
            const Eigen::VectorXd trial = solution + scale * (proposed - solution);
            const double cost = objective(trial, nullptr, nullptr);
            if (std::isfinite(cost) &&
                cost < best_cost - 1e-9 * std::max(1.0, std::abs(best_cost))) {
                solution = trial;
                best_cost = cost;
                accepted = true;
                break;
            }
        }
        if (!accepted)
            break;
    }
    return std::isfinite(objective(solution, &last_obstacle_cost_, &last_obstacle_distance_));
}

bool MpcSolver::solve(const State& curr, const std::vector<ReferencePoint>& ref_traj,
    Control& out_u, std::vector<State>* out_pred, const ObstacleSampler& obstacles) {
    const int N = config_.horizon;
    last_obstacle_cost_ = 0.0;
    last_obstacle_distance_ = 0.0;
    last_obstacle_iterations_ = 0;
    if (N <= 0 || static_cast<int>(ref_traj.size()) < N || !std::isfinite(config_.dt) ||
        config_.dt <= 0.0 || !std::isfinite(curr.x) || !std::isfinite(curr.y) ||
        !std::isfinite(curr.yaw))
        return false;
    for (int k = 0; k < N; ++k)
        if (!ref_traj[k].pos.allFinite() || !ref_traj[k].vel.allFinite() ||
            !std::isfinite(ref_traj[k].yaw) || !std::isfinite(ref_traj[k].yaw_rate))
            return false;
    if (!buildCondensedQP(curr, ref_traj, hessian_, gradient_, lower_, upper_, constraints_,
            constraint_lower_, constraint_upper_))
        return false;
    Eigen::VectorXd solution;
    if (!solveQP(hessian_, gradient_, lower_, upper_, constraints_, constraint_lower_,
            constraint_upper_, solution) ||
        !optimizeObstacles(curr, obstacles, solution))
        return false;
    if (out_pred) {
        out_pred->clear();
        out_pred->reserve(N + 1);
        out_pred->push_back(curr);
        State state = curr;
        for (int k = 0; k < N; ++k) {
            state.vx = solution[3 * k];
            state.vy = solution[3 * k + 1];
            state.omega = solution[3 * k + 2];
            state.x += config_.dt * state.vx;
            state.y += config_.dt * state.vy;
            state.yaw += config_.dt * state.omega;
            out_pred->push_back(state);
        }
    }
    last_u_global_ = solution.head<3>();
    out_u = {solution[0], solution[1], solution[2]};
    return true;
}

} // namespace mas2027_nav_executor
