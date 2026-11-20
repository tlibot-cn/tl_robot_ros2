#ifndef TL_DRIVER__DRIVER_NODE_HPP_
#define TL_DRIVER__DRIVER_NODE_HPP_

// common
#include <chrono>
#include <exception>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

// ROS2
#include <rmw/qos_profiles.h>
#include <rclcpp/rclcpp.hpp>

#include "arm_session.hpp"
#include "kinematics_local.hpp"
#include "node/publishers.hpp"

namespace tl_driver
{
namespace detail
{
/// @brief 响应是否带 `success` 字段（大多数自定义服务与 std_srvs；Fk / Ik 例外，用 status）。
template <typename ResponseT, typename = void>
struct has_success : std::false_type
{
};

template <typename ResponseT>
struct has_success<ResponseT, std::void_t<decltype(std::declval<ResponseT&>().success)>> : std::true_type
{
};

/// @brief 响应是否带 `message` 字段。
template <typename ResponseT, typename = void>
struct has_message : std::false_type
{
};

template <typename ResponseT>
struct has_message<ResponseT, std::void_t<decltype(std::declval<ResponseT&>().message)>> : std::true_type
{
};

/// @brief 响应是否带 `status` 字段（Fk / Ik 直接暴露 SDK 返回值）。
template <typename ResponseT, typename = void>
struct has_status : std::false_type
{
};

template <typename ResponseT>
struct has_status<ResponseT, std::void_t<decltype(std::declval<ResponseT&>().status)>> : std::true_type
{
};

/// @brief 置业务失败结果：有 `success` 写 false，否则写原始 status 失败码。
template <typename ResponseT>
void mark_service_failure(ResponseT& response, int failure_code)
{
  if constexpr (has_success<ResponseT>::value)
  {
    response.success = false;
  }
  else if constexpr (has_status<ResponseT>::value)
  {
    response.status = failure_code;
  }
}

/// @brief 写失败说明文本。
template <typename ResponseT>
void set_service_message(ResponseT& response, const std::string& text)
{
  if constexpr (has_message<ResponseT>::value)
  {
    response.message = text;
  }
}

/// @brief 取日志用文本：有 `message` 用它，否则为空串。
template <typename ResponseT>
const std::string& service_message(const ResponseT& response)
{
  if constexpr (has_message<ResponseT>::value)
  {
    return response.message;
  }
  else
  {
    static const std::string empty;
    return empty;
  }
}
} // namespace detail

class MotionActionServers;

/// @brief 服务回调抛异常时写入的 status（Fk / Ik 无 success 字段，用 -1 表示参数/内部错误）。
inline constexpr int kInternalErrorStatus = -1;

/// @brief 机械臂驱动节点：参数、回调组、实体创建与服务/话题/action 注册。
/// @note 回调实现按域分布：服务在 src/node/services_*.cpp，话题在 src/node/topics.cpp，
///       action 在 src/node/actions_motion.cpp，由 node/registrars.hpp 声明的注册函数挂载。
class DriverNode : public rclcpp::Node
{
public:
  /// @brief 普通节点模式（`tl_driver` 可执行文件）构造。
  /// @note 节点名固定为 `tl_driver`，执行器线程数取自 `executor_threads` 参数。
  DriverNode();

  /// @brief 组件模式构造，由 `rclcpp_components` 组件容器注入 NodeOptions。
  /// @param[in] options 节点选项（参数覆盖、`__node`/`__ns` 重映射等由容器提供）
  /// @note 执行器由容器提供，`executor_threads` 参数不再生效；须使用多线程容器
  ///       （`component_container_mt`），否则 monitor 组的长耗时查询会阻塞运动服务。
  explicit DriverNode(const rclcpp::NodeOptions& options);

  ~DriverNode();

  /// @brief 连接控制器并完成上电流程，由构造函数末尾调用。
  /// @note 连接或切入示教模式失败即抛异常，由 main 返回 `EXIT_FAILURE`。
  void init();

  /// @brief 会话访问，供各域 handler 与 action 服务使用。
  /// @return 会话对象引用
  ArmSession& session() noexcept
  {
    return session_;
  }

  /// @brief 会话只读访问（action feedback、诊断路径）。
  const ArmSession& session() const noexcept
  {
    return session_;
  }

  /// @brief 关节数，由 arm_joints 参数长度决定。
  /// @return 关节数
  int ndof() const noexcept
  {
    return ndof_;
  }

  /// @brief 启动时构建的本地运动学模型（只读）。
  /// @return 本地模型引用；`available()` 为 false 时解算一律失败
  const LocalKinematics& local_kinematics() const noexcept
  {
    return local_kinematics_;
  }

  /// @brief 连续状态流间隔（ms），用于帧龄判定。
  int state_stream_interval_ms() const noexcept
  {
    return state_stream_interval_ms_;
  }

  /// @brief 执行器线程数（启动参数，构造期读取）。
  int executor_threads() const noexcept
  {
    return executor_threads_;
  }

  /// @brief 是否有运动 action goal 正在执行。
  bool motion_action_active() const;

  /// @brief 记录外部运动指令，供 action goal 拒绝紧随其后的并发运动。
  void note_external_motion();

  /// @brief 运动 action 默认超时（秒）。
  double motion_action_timeout() const noexcept
  {
    return motion_action_timeout_;
  }

  /// @brief 轨迹回放 action 默认超时（秒）。
  double track_action_timeout() const noexcept
  {
    return track_action_timeout_;
  }

  /// @brief 创建服务并持有其生命周期，供各域 register_*_services 使用。
  /// @note 包装 `rclcpp::Node::create_service`（固定 `rmw_qos_profile_services_default` 与服务回调组），
  ///       并把服务存入 `services_` 保活——rclcpp Humble 只弱引用已创建的服务，不持有即注销。
  /// @note 与下方 `create_subscription` 一并隐藏 `rclcpp::Node` 的同名重载（名称隐藏）。
  /// @tparam ServiceT 服务类型，如 tl_ros2_interface::srv::SetSpeed
  /// @tparam CallbackT 回调类型
  /// @param[in] name 服务名（含 `/tl_driver/` 前缀）
  /// @param[in] callback 该域的服务回调
  /// @return 服务句柄
  template <typename ServiceT, typename CallbackT>
  typename rclcpp::Service<ServiceT>::SharedPtr create_service(const std::string& name, CallbackT&& callback)
  {
    // 异常绝不允许越过回调边界：rclcpp 不捕获服务回调异常，逃逸会终止整个进程。
    using ResponseT = typename ServiceT::Response;
    using GuardedCallback =
        std::function<void(std::shared_ptr<typename ServiceT::Request>, std::shared_ptr<ResponseT>)>;
    GuardedCallback guarded =
        [logger = this->get_logger(), clock = this->get_clock(), service_name = name,
         cb = std::forward<CallbackT>(callback)](std::shared_ptr<typename ServiceT::Request> request,
                                                 std::shared_ptr<typename ServiceT::Response> response) mutable
    {
      try
      {
        cb(request, response);
      }
      catch (const std::exception& e)
      {
        RCLCPP_ERROR(logger, "[Service %s]: callback threw exception: %s", service_name.c_str(), e.what());
        detail::mark_service_failure(*response, kInternalErrorStatus);
        detail::set_service_message(*response, std::string("Internal error: ") + e.what());
        return;
      }
      catch (...)
      {
        RCLCPP_ERROR(logger, "[Service %s]: callback threw unknown exception", service_name.c_str());
        detail::mark_service_failure(*response, kInternalErrorStatus);
        detail::set_service_message(*response, "Internal error: unknown exception");
        return;
      }

      // 回调结果在边界统一打印：成功 INFO、业务失败 WARN，均 1 s 节流。
      // 部分服务会被高频调用（tl_teleop 每帧 coord_transform，约 100 Hz），不可逐次打印。
      const std::string& message = detail::service_message(*response);
      if constexpr (detail::has_success<ResponseT>::value)
      {
        if (response->success)
        {
          RCLCPP_INFO_THROTTLE(logger, *clock, 1000, "[Service %s]: success, message=\"%s\"", service_name.c_str(),
                               message.c_str());
        }
        else
        {
          RCLCPP_WARN_THROTTLE(logger, *clock, 1000, "[Service %s]: failed, message=\"%s\"", service_name.c_str(),
                               message.c_str());
        }
      }
      else if constexpr (detail::has_status<ResponseT>::value)
      {
        // Fk / Ik 直接返回 SDK 状态码，边界不替调用方解释成功/失败。
        RCLCPP_INFO_THROTTLE(logger, *clock, 1000, "[Service %s]: status=%d, message=\"%s\"", service_name.c_str(),
                             response->status, message.c_str());
      }
      else
      {
        RCLCPP_INFO_THROTTLE(logger, *clock, 1000, "[Service %s]: completed", service_name.c_str());
      }
    };

    // 注册期必须先经 select_service_group() 选定域组；注册结束后该指针清空。
    if (!selected_service_group_)
    {
      throw std::logic_error("service callback group not selected for " + name);
    }
    auto service = rclcpp::Node::create_service<ServiceT>(name, std::move(guarded), rmw_qos_profile_services_default,
                                                          selected_service_group_);
    services_.push_back(service);
    return service;
  }

  /// @brief 创建订阅并持有其生命周期（回调组为话题组）。
  /// @note 同 create_service：存入 `subscriptions_` 保活；订阅选项取自 `topic_options_`，
  ///       该成员须在 create_callback_groups() 中绑定话题回调组。
  /// @tparam MessageT 消息类型
  /// @tparam CallbackT 回调类型
  /// @param[in] name 话题名（含 `/tl_driver/` 前缀）
  /// @param[in] qos 队列深度
  /// @param[in] callback 话题回调
  /// @return 订阅句柄
  template <typename MessageT, typename CallbackT>
  typename rclcpp::Subscription<MessageT>::SharedPtr create_subscription(const std::string& name, const size_t qos,
                                                                         CallbackT&& callback)
  {
    auto subscription =
        rclcpp::Node::create_subscription<MessageT>(name, qos, std::forward<CallbackT>(callback), topic_options_);
    subscriptions_.push_back(subscription);
    return subscription;
  }

private:
  /// @brief 两种公开构造共用的实现。
  /// @param[in] options 节点选项
  /// @param[in] standalone true 表示由本包可执行文件启动（自带执行器），false 表示组件模式
  DriverNode(const rclcpp::NodeOptions& options, bool standalone);

  /// @brief 声明并读取节点参数。
  void declare_parameters();

  /// @brief 创建服务域/话题/定时器/action 互斥回调组。
  void create_callback_groups();

  /// @brief 设置后续 `create_service` 注册到哪个服务回调组（仅构造期使用）。
  /// @param[in] group 服务回调组
  void select_service_group(const rclcpp::CallbackGroup::SharedPtr& group);

  /// @brief 按域注册全部服务、话题与 action。
  void register_entities();

  /// @brief 按配置创建监测与 line_speed 定时器（频率为 0 时不创建）。
  void create_aux_timers();

  std::string arm_ip_{"192.168.1.13"};
  std::string arm_port_{"6001"};
  std::string arm_port_aux_{"7000"};
  std::string arm_type_;

  std::vector<std::string> arm_joints_;
  int executor_threads_{8};
  int ndof_{0};
  bool standalone_{true}; ///< 独立进程模式（自带执行器）；组件模式为 false

  int state_stream_interval_ms_{10};
  double joint_monitor_rate_{2.0};
  double line_speed_rate_{10.0};
  double motion_action_timeout_{60.0};
  double track_action_timeout_{600.0};

  ArmSession session_;
  // 启动时由控制器参数构建一次，之后只读；不随运行期改 DH/工具而更新。
  LocalKinematics local_kinematics_;

  std::unique_ptr<tl_driver::StatePublishers> publishers_;
  std::unique_ptr<tl_driver::MotionActionServers> actions_;

  // 回调组持有者：必须始终持有强引用。
  // rclcpp 的 Node 只弱引用回调组（node_base 内部为 WeakPtr），实体也只弱引用；
  // 这些成员的强引用一旦释放，对应组即被销毁，组内所有实体将「能列出、永不回调」。
  rclcpp::CallbackGroup::SharedPtr service_group_;
  rclcpp::CallbackGroup::SharedPtr motion_service_group_;
  rclcpp::CallbackGroup::SharedPtr topic_group_;
  rclcpp::CallbackGroup::SharedPtr monitor_group_;
  rclcpp::CallbackGroup::SharedPtr line_speed_group_;
  rclcpp::CallbackGroup::SharedPtr action_group_;

  // 注册期当前目标组：仅作为 select_service_group() → create_service() 的传参槽位，
  // 不得与上面的持有者共用成员，否则重置它会把组一起销毁。
  rclcpp::CallbackGroup::SharedPtr selected_service_group_;
  rclcpp::SubscriptionOptions topic_options_;

  // 节点需持有服务/订阅对象，否则对象析构即注销
  std::vector<rclcpp::ServiceBase::SharedPtr> services_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;

  rclcpp::TimerBase::SharedPtr monitor_timer_;
  rclcpp::TimerBase::SharedPtr line_speed_timer_;
};

} // namespace tl_driver

#endif // TL_DRIVER__DRIVER_NODE_HPP_
