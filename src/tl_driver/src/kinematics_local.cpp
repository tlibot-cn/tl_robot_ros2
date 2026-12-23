/// @file kinematics_local.cpp
/// @brief 本地运动学封装实现：启动构建、工具手同步与 6/7 轴分派。

#include "kinematics_local.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include "arm_client.hpp"
#include "convert/units.hpp"
#include "tl_interface.h"

namespace tl_driver
{
namespace
{
/// @brief 把控制器当前生效工具手同步到本地模型。
/// @note 编号 0 视为无工具手（恒等变换）；非 0 编号读取失败则整体失败，
///       避免本地模型按法兰解算却对外声称是 TCP。
template <int DOF>
tl::Result set_tool_from_controller(tl::SOCKETFD fd, tl::RobotModel<DOF>& kin, std::string& error)
{
  int tool_num = 0;
  tl::Result ret = tl::get_tool_hand_number(fd, tool_num);
  if (ret != tl::Result::SUCCESS)
  {
    error = std::string("read active tool number failed: ") + arm_client::result_to_string(ret);
    return ret;
  }
  if (tool_num == 0)
  {
    return tl::Result::SUCCESS;
  }

  tl::ToolParam param{};
  ret = tl::get_tool_hand_param(fd, tool_num, param);
  if (ret != tl::Result::SUCCESS)
  {
    error = "read tool #" + std::to_string(tool_num) + " failed: " + arm_client::result_to_string(ret);
    return ret;
  }

  typename tl::RobotModel<DOF>::Poses tool{param.X,
                                           param.Y,
                                           param.Z,
                                           convert::deg_to_rad(param.A),
                                           convert::deg_to_rad(param.B),
                                           convert::deg_to_rad(param.C)};
  if (kin.set_tool(tool) != tl::KinematicsStatus::OK)
  {
    error = "tool #" + std::to_string(tool_num) + " transform rejected (non-finite or invalid values)";
    return tl::Result::PARAM_ERR;
  }
  return tl::Result::SUCCESS;
}

/// @brief TCB705V 已验证 DH 参数（标准 DH；字段顺序 a, alpha, d, theta）。
///        与控制器正运动学在随机工作空间姿态下实测完全一致（偏差 0.0000mm / 0.0000°），
///        仅作为控制器 DH 回读无效时的最后兜底。
constexpr std::array<tl::DHLink, 7> kTcb705vDefaultDh{{
    {0.0, -90.0, 242.0, 0.0},
    {0.0, 90.0, 0.0, 0.0},
    {0.0, -90.0, 270.0, 0.0},
    {0.0, -90.0, 0.0, -90.0},
    {0.0, 90.0, 230.0, 0.0},
    {0.0, -90.0, 0.0, 90.0},
    {0.0, 0.0, 195.0, 0.0},
}};

std::string to_upper_copy(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(),
                 [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  return value;
}

bool is_tcb705v(const std::string& arm_type)
{
  return to_upper_copy(arm_type) == "TCB705V";
}

/// @brief 与 SDK make_model 的 DH 退化守卫一致：中间段 a=d=0 且 alpha 为 0/±180 视为退化；
///        末段 a/alpha/d 全零视为退化。
template <int DOF>
bool dh_links_usable(const typename tl::RobotModel<DOF>::Links& links) noexcept
{
  for (const tl::DHLink& link : links)
  {
    if (!std::isfinite(link.a) || !std::isfinite(link.alpha) || !std::isfinite(link.d) ||
        !std::isfinite(link.theta))
    {
      return false;
    }
  }
  for (std::size_t i = 0; i + 1 < static_cast<std::size_t>(DOF); ++i)
  {
    const tl::DHLink& link = links[i];
    if (link.a == 0.0 && link.d == 0.0 && std::fmod(link.alpha, 180.0) == 0.0)
    {
      return false;
    }
  }
  const tl::DHLink& last = links[static_cast<std::size_t>(DOF) - 1];
  return !(last.a == 0.0 && last.alpha == 0.0 && last.d == 0.0);
}

/// @brief 直接由控制器 DH + 逐轴关节限位构造模型参数（不依赖 make_model 的机型校验）。
///        get_robot_type 返回非 7 轴/失败导致 make_model 返回 PARAM_ERR 时作为兜底。
template <int DOF>
tl::Result read_links_and_limits(tl::SOCKETFD fd, const std::string& arm_type,
                                 typename tl::RobotModel<DOF>::Links& links,
                                 typename tl::RobotModel<DOF>::Limits& limits, std::string& source,
                                 std::string& error)
{
  tl::RobotDHParam dh{};
  const tl::Result dh_ret = tl::get_robot_dh_param(fd, dh);
  if (dh_ret == tl::Result::SUCCESS)
  {
    for (std::size_t i = 0; i < static_cast<std::size_t>(DOF); ++i)
    {
      links[i] = tl::DHLink{dh.a[i], dh.alpha[i], dh.d[i], dh.theta[i]};
    }
  }

  if (dh_ret != tl::Result::SUCCESS || !dh_links_usable<DOF>(links))
  {
    if (DOF == 7 && is_tcb705v(arm_type))
    {
      for (std::size_t i = 0; i < static_cast<std::size_t>(DOF); ++i)
      {
        links[i] = kTcb705vDefaultDh[i];
      }
      source = "tcb705v_default_dh";
    }
    else
    {
      if (dh_ret != tl::Result::SUCCESS)
      {
        error = std::string("read DH failed: ") + arm_client::result_to_string(dh_ret);
        return dh_ret;
      }
      error = "controller DH is degenerate/invalid";
      return tl::Result::PARAM_ERR;
    }
  }
  else
  {
    source = "controller_dh";
  }

  for (int axis = 1; axis <= DOF; ++axis)
  {
    tl::RobotJointParam param{};
    const tl::Result ret = tl::get_robot_joint_param(fd, axis, param);
    if (ret != tl::Result::SUCCESS)
    {
      error = "read joint " + std::to_string(axis) + " limit failed: " + arm_client::result_to_string(ret);
      return ret;
    }
    tl::JointLimit& limit = limits[static_cast<std::size_t>(axis - 1)];
    limit.min = param.minPos;
    limit.max = param.maxPos;
    if (!std::isfinite(limit.min) || !std::isfinite(limit.max) || !(limit.min < limit.max))
    {
      error = "joint " + std::to_string(axis) + " limit invalid";
      return tl::Result::PARAM_ERR;
    }
  }
  return tl::Result::SUCCESS;
}

template <int DOF>
tl::Result build_model_from_controller_dh(tl::SOCKETFD fd, const std::string& arm_type,
                                          std::optional<tl::RobotModel<DOF>>& out, std::string& source,
                                          std::string& error)
{
  typename tl::RobotModel<DOF>::Links links{};
  typename tl::RobotModel<DOF>::Limits limits{};
  const tl::Result ret = read_links_and_limits<DOF>(fd, arm_type, links, limits, source, error);
  if (ret != tl::Result::SUCCESS)
  {
    out.reset();
    return ret;
  }
  out.emplace(links, limits);
  if (!out->is_valid())
  {
    out.reset();
    error = "constructed local model is invalid (DH/limits)";
    return tl::Result::PARAM_ERR;
  }
  return tl::Result::SUCCESS;
}
} // namespace

void LocalKinematics::build(int fd, int ndof, const std::string& arm_type)
{
  kin6_.reset();
  kin7_.reset();
  dof_ = 0;
  available_ = false;
  error_.clear();
  source_.clear();

  if (ndof != 6 && ndof != 7)
  {
    error_ = "local kinematics supports 6- or 7-axis robots only, got " + std::to_string(ndof);
    return;
  }

  tl::Result ret = tl::Result::SUCCESS;
  if (ndof == 6)
  {
    kin6_.emplace();
    ret = tl::make_model<6>(fd, *kin6_);
  }
  else
  {
    kin7_.emplace();
    ret = tl::make_model<7>(fd, *kin7_);
  }

  if (ret == tl::Result::SUCCESS)
  {
    source_ = "make_model";
  }
  else
  {
    // 控制器 get_robot_type 异常（如返回 NONE）会让 make_model 在机型校验阶段直接 PARAM_ERR，
    // 此时改由控制器回读 DH + 逐轴限位直接构造 RobotModel。
    const std::string make_model_error = arm_client::result_to_string(ret);
    std::string fallback_source;
    std::string fallback_error;
    tl::Result fallback_ret = tl::Result::SUCCESS;
    if (ndof == 6)
    {
      fallback_ret = build_model_from_controller_dh<6>(fd, arm_type, kin6_, fallback_source, fallback_error);
    }
    else
    {
      fallback_ret = build_model_from_controller_dh<7>(fd, arm_type, kin7_, fallback_source, fallback_error);
    }
    if (fallback_ret != tl::Result::SUCCESS)
    {
      kin6_.reset();
      kin7_.reset();
      error_ = "make_model failed: " + make_model_error + "; DH fallback failed: " + fallback_error;
      return;
    }
    source_ = fallback_source;
  }

  std::string tool_error;
  ret = ndof == 6 ? set_tool_from_controller(fd, *kin6_, tool_error) : set_tool_from_controller(fd, *kin7_, tool_error);
  if (ret != tl::Result::SUCCESS)
  {
    kin6_.reset();
    kin7_.reset();
    error_ = tool_error;
    source_.clear();
    return;
  }

  dof_ = ndof;
  available_ = true;
}

tl::KinematicsStatus LocalKinematics::fk(const std::vector<double>& joints_deg, Pose& pose) const noexcept
{
  if (!available_ || joints_deg.size() < static_cast<std::size_t>(dof_))
  {
    return tl::KinematicsStatus::PARAM_ERR;
  }

  if (dof_ == 6)
  {
    tl::RobotModel<6>::Joints q{};
    std::copy_n(joints_deg.begin(), 6, q.begin());
    return kin6_->fk(q, pose);
  }

  tl::RobotModel<7>::Joints q{};
  std::copy_n(joints_deg.begin(), 7, q.begin());
  return kin7_->fk(q, pose);
}

tl::KinematicsStatus LocalKinematics::ik(const Pose& pose, const std::vector<double>& ref_joints_deg, int form,
                                         double arm_angle_rad, bool lock_form,
                                         std::array<double, 7>& joints_deg, int& axes,
                                         int& resolved_form) const noexcept
{
  axes = 0;
  resolved_form = (form >= 1 && form <= 8) ? form : 0;
  if (!available_ || ref_joints_deg.size() < static_cast<std::size_t>(dof_))
  {
    return tl::KinematicsStatus::PARAM_ERR;
  }

  if (dof_ == 6)
  {
    tl::RobotModel<6>::Joints q{};
    tl::RobotModel<6>::Joints ref{};
    std::copy_n(ref_joints_deg.begin(), 6, ref.begin());
    // 6 轴无冗余自由度：给有限臂角会被 SDK 判为 PARAM_ERR，必须显式传“未指定”。
    tl::IKOptions options;
    options.form = form;
    options.arm_angle_rad = tl::kArmAngleNone;
    if (lock_form)
    {
      options.branch_policy = tl::BranchPolicy::LOCK_FORM;
    }
    const tl::KinematicsStatus status = kin6_->ik(pose, q, ref, options);
    if (status >= tl::KinematicsStatus::OK && status <= tl::KinematicsStatus::BRANCH_SWITCHED)
    {
      std::copy_n(q.begin(), 6, joints_deg.begin());
      axes = 6;
    }
    return status;
  }

  tl::RobotModel<7>::Joints q{};
  tl::RobotModel<7>::Joints ref{};
  std::copy_n(ref_joints_deg.begin(), 7, ref.begin());
  tl::IKOptions options;
  options.form = form;
  options.arm_angle_rad = arm_angle_rad;
  if (lock_form)
  {
    options.branch_policy = tl::BranchPolicy::LOCK_FORM;
    // 参考关节处于分支重合/腕奇异位形时，SDK 的 LOCK_FORM 会退化为 NEAREST 选支，
    // 可能在无提示的情况下换支。这里先用参考关节自身位姿枚举候选，找出最接近参考
    // 解的 form，改为显式指定 form，保证锁定期间分支唯一。
    if (options.form == 0 && std::isfinite(arm_angle_rad))
    {
      tl::RobotModel<7>::Poses ref_pose{};
      if (kin7_->fk(ref, ref_pose) == tl::KinematicsStatus::OK)
      {
        std::vector<tl::IKSolution> candidates;
        candidates.reserve(tl::kMaxBranches);
        const tl::KinematicsStatus all_status =
            kin7_->ik_all(ref_pose, candidates, arm_angle_rad, false);
        if ((all_status == tl::KinematicsStatus::OK ||
             all_status == tl::KinematicsStatus::SINGULAR_WRIST) &&
            !candidates.empty())
        {
          double best_dist = std::numeric_limits<double>::infinity();
          int best_form = 0;
          for (const tl::IKSolution& candidate : candidates)
          {
            double dist = 0.0;
            for (int i = 0; i < 7; ++i)
            {
              const double diff = std::remainder(candidate.q[i] - ref[i], 360.0);
              dist = std::max(dist, std::abs(diff));
            }
            if (dist < best_dist)
            {
              best_dist = dist;
              best_form = candidate.form;
            }
          }
          if (best_form >= 1 && best_form <= 8 && best_dist < 5.0)
          {
            options.form = best_form;
          }
        }
      }
    }
  }
  resolved_form = (options.form >= 1 && options.form <= 8) ? options.form : 0;
  const tl::KinematicsStatus status = kin7_->ik(pose, q, ref, options);
  if (status >= tl::KinematicsStatus::OK && status <= tl::KinematicsStatus::BRANCH_SWITCHED)
  {
    std::copy_n(q.begin(), 7, joints_deg.begin());
    axes = 7;
  }
  return status;
}

tl::KinematicsStatus LocalKinematics::arm_angle_of(const std::vector<double>& joints_deg,
                                                   double& arm_angle_rad) const noexcept
{
  if (!available_ || dof_ != 7 || joints_deg.size() < 7)
  {
    return tl::KinematicsStatus::PARAM_ERR;
  }

  tl::RobotModel<7>::Joints q{};
  std::copy_n(joints_deg.begin(), 7, q.begin());
  return kin7_->arm_angle_of(q, arm_angle_rad);
}

} // namespace tl_driver
