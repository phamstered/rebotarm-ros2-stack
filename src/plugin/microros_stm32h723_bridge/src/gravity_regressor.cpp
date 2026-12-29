// SPDX-License-Identifier: MIT
#include "microros_stm32h723_bridge/gravity_regressor.hpp"
#include "microros_stm32h723_bridge/gravity_table_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <Eigen/Core>
#include <Eigen/SVD>

namespace microros_stm32h723_bridge::gravity_identification
{
Matrix regressor(const ArmValues & q) noexcept
{
  // dU/dq for the ten independent columns of Pinocchio's torque regressor
  // at dq=ddq=0. The zero-mass first moment has no translational term.
  // Only R(2,:) and its derivatives are needed. The generated joint chain
  // is checked against the physical URDF before admitting a task/model.
  using Row = std::array<double, 3>;
  Matrix out{};
  Row height{0, 0, 1};
  std::array<Row, kArmDof> gradient{};
  for (std::size_t j = 0; j < q.size(); ++j) {
    const auto & joint = table::bodies[j];
    const double angle = joint.spin * q[j];
    const double c = std::cos(angle), s = std::sin(angle);
    const auto rotate = [&](const Row & row) {
        Row r{};
        for (std::size_t k = 0; k < 3; ++k) {
          for (std::size_t i = 0; i < 3; ++i) {r[k] += row[i] * joint.rotation[k][i];}
        }
        return Row{c * r[0] + s * r[1], c * r[1] - s * r[0], r[2]};
      };
    height = rotate(height);
    for (std::size_t i = 0; i < j; ++i) {gradient[i] = rotate(gradient[i]);}
    gradient[j] = {joint.spin * height[1], -joint.spin * height[0], 0};
    if (!j) {continue;}
    for (std::size_t i = 0; i <= j; ++i) {
      out[i][2 * (j - 1)] = 9.81 * gradient[i][0];
      out[i][2 * (j - 1) + 1] = 9.81 * gradient[i][1];
    }
  }
  return out;
}

ArmValues predict(const Matrix & matrix, const Parameters & parameters) noexcept
{
  ArmValues result{};
  for (std::size_t j = 0; j < result.size(); ++j) {
    for (std::size_t i = 0; i < parameters.size(); ++i) {
      result[j] += matrix[j][i] * parameters[i];
    }
  }
  return result;
}

void GravityPose::add(const ArmValues & q, const ArmValues & torque, const ArmValues & urdf)
{
  const auto finite = [](double n) {return std::isfinite(n);};
  for (const auto * values : {&q, &torque, &urdf}) {
    if (!std::all_of(values->begin(), values->end(), finite)) {
      throw std::invalid_argument("回归输入包含无效数值");
    }
  }
  const auto y = regressor(q);
  ++samples;
  for (std::size_t j = 0; j < q.size(); ++j) {
    for (std::size_t i = 0; i < kParameterCount; ++i) {
      rows[j][i] += (y[j][i] - rows[j][i]) / samples;
    }
    measured[j] += (torque[j] - measured[j]) / samples;
    nominal[j] += (urdf[j] - nominal[j]) / samples;
  }
}

namespace
{
void validate_design(std::size_t count, uint32_t mask)
{
  if ((count != 12 && count != 24) || !mask || (mask & ~0x3eu)) {
    throw std::invalid_argument("需要完整的 12/24 姿和可观测轴，J1 仅作诊断");
  }
}

double condition(Eigen::JacobiSVD<Eigen::MatrixXd> & svd)
{
  svd.setThreshold(1e-9);
  if (svd.rank() != kParameterCount) {
    throw std::runtime_error("重力矩阵秩不足 " + std::to_string(svd.rank()) + "/10");
  }
  return svd.singularValues()[0] / svd.singularValues()[kParameterCount - 1];
}

struct Model
{
  Parameters beta;
  unsigned rank;
  double condition;
};

Model fit(const std::vector<GravityPose> & poses, uint32_t mask, int excluded)
{
  Eigen::MatrixXd x(poses.size() * kArmDof, kParameterCount);
  Eigen::VectorXd y(x.rows());
  Eigen::Index n = 0;
  for (std::size_t k = 0; k < poses.size(); ++k) {
    if (static_cast<int>(k % 4) == excluded) {continue;}
    const auto & p = poses[k];
    if (p.samples < 5) {throw std::invalid_argument("每姿至少需要五个独立反馈时刻");}
    for (std::size_t j = 0; j < kArmDof; ++j) {
      if (!joint_active(mask, j)) {continue;}
      for (std::size_t i = 0; i < kParameterCount; ++i) {x(n, i) = p.rows[j][i];}
      y(n++) = p.measured[j];
    }
  }
  x.conservativeResize(n, Eigen::NoChange);
  y.conservativeResize(n);
  if (!x.allFinite() || !y.allFinite()) {throw std::invalid_argument("矩阵含无效值");}
  Model model{};
  Eigen::MatrixXd weighted = x;
  Eigen::VectorXd rhs = y;
  for (int pass = 0; pass < 5; ++pass) {
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(weighted, Eigen::ComputeThinU | Eigen::ComputeThinV);
    model.condition = condition(svd);
    model.rank = static_cast<unsigned>(svd.rank());
    const Eigen::VectorXd beta = svd.solve(rhs);
    if (!beta.allFinite()) {throw std::runtime_error("求解参数无效");}
    std::copy_n(beta.data(), kParameterCount, model.beta.begin());
    // Huber IRLS, retaining every pose for the independent validation below.
    const Eigen::VectorXd residual = (x * beta - y).cwiseAbs();
    std::vector<double> offsets(residual.data(), residual.data() + n);
    const double delta = std::max(.01, 1.345 * 1.4826 * median(std::move(offsets)));
    if (residual.maxCoeff() <= delta) {break;}
    for (Eigen::Index i = 0; i < n; ++i) {
      const double root = std::sqrt(delta / std::max(delta, residual[i]));
      weighted.row(i) = root * x.row(i);
      rhs[i] = root * y[i];
    }
  }
  return model;
}
}  // namespace

DesignQuality design_quality(const std::vector<ArmValues> & poses, uint32_t mask)
{
  validate_design(poses.size(), mask);
  DesignQuality result{};
  for (int fold = -1; fold < 4; ++fold) {
    Eigen::MatrixXd x(poses.size() * kArmDof, kParameterCount);
    Eigen::Index n = 0;
    for (std::size_t k = 0; k < poses.size(); ++k) {
      if (static_cast<int>(k % 4) == fold) {continue;}
      const auto y = regressor(poses[k]);
      for (std::size_t j = 0; j < kArmDof; ++j) {
        if (!joint_active(mask, j)) {continue;}
        for (std::size_t i = 0; i < kParameterCount; ++i) {x(n, i) = y[j][i];}
        ++n;
      }
    }
    x.conservativeResize(n, Eigen::NoChange);
    if (!x.allFinite()) {throw std::invalid_argument("矩阵含无效值");}
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(x);
    if (fold < 0) {
      result.condition = condition(svd);
      result.rank = static_cast<unsigned>(svd.rank());
    } else {
      result.worst_fold_condition = std::max(result.worst_fold_condition, condition(svd));
    }
  }
  return result;
}

GravityResult solve_gravity(const std::vector<GravityPose> & poses, uint32_t mask)
{
  validate_design(poses.size(), mask);
  const auto full = fit(poses, mask, -1);
  GravityResult result{};
  result.beta = full.beta;
  result.rank = full.rank;
  result.condition = full.condition;
  bool stable = full.condition <= 100;
  std::array<Model, 4> folds;
  for (int fold = 0; fold < 4; ++fold) {
    folds[fold] = fit(poses, mask, fold);
    result.worst_fold_condition = std::max(result.worst_fold_condition, folds[fold].condition);
    stable &= folds[fold].condition <= 100;
  }
  const auto square = [](double x) {return x * x;};
  for (std::size_t k = 0; k < poses.size(); ++k) {
    const auto & p = poses[k];
    const auto in = predict(p.rows, full.beta);
    const auto test = predict(p.rows, folds[k % 4].beta);
    for (std::size_t j = 0; j < kArmDof; ++j) {
      // Relative improvement alone can let a corrupted pose pass. This
      // absolute held-out gate only makes the report diagnostic, never
      // drops observations or certifies that no contact occurred.
      result.peak_held_out = std::max(result.peak_held_out, std::abs(test[j] - p.measured[j]));
      if (result.peak_held_out > 1.0) {stable = false;}
      result.rmse[j] += square(in[j] - p.measured[j]);
      result.held_out[j] += square(test[j] - p.measured[j]);
      result.baseline[j] += square(p.nominal[j] - p.measured[j]);
    }
  }
  std::size_t count = 0;
  for (std::size_t j = 0; j < kArmDof; ++j) {
    if (joint_active(mask, j)) {
      ++count;
      result.training_error += result.rmse[j];
      result.validation_error += result.held_out[j];
      result.baseline_error += result.baseline[j];
    }
    for (auto * v : {&result.rmse, &result.held_out, &result.baseline}) {
      (*v)[j] = std::sqrt((*v)[j] / poses.size());
      if (!std::isfinite((*v)[j])) {throw std::runtime_error("重力验证误差无效");}
    }
    // Even diagnostic axes are affected by a cross-joint model.
    if (result.held_out[j] > result.baseline[j] + 1e-7) {stable = false;}
  }
  for (auto * value : {&result.training_error, &result.validation_error, &result.baseline_error}) {
    *value = std::sqrt(*value / (poses.size() * count));
  }
  result.applicable = stable && result.validation_error + 1e-7 < result.baseline_error;
  result.message = result.applicable ? "留姿验证通过，待人工复核" :
    "矩阵条件或留姿验证未通过，仅供诊断，禁止应用";
  return result;
}
}  // namespace microros_stm32h723_bridge::gravity_identification

#include "microros_stm32h723_bridge/identification_state.hpp"
namespace microros_stm32h723_bridge::identification
{
CompensationState & compensation_state() noexcept
{
  static CompensationState state;
  return state;
}
}  // namespace microros_stm32h723_bridge::identification
