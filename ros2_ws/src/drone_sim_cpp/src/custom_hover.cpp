// PX4 外部自定义飞行模式示例：CustomHover（位置悬停模式）
// ============================================================
// 目的：课程第 2 章 4.2 节讲了「自定义飞行模式的边界」，但仓库里没有能跑的实现。
// 本节点用 px4_ros2_cpp（PX4 官方 BSD-3 库，已 vendor 在 third_party/）注册一个
// 外部模式：激活后保持当前位置悬停，失活则让出控制权。
//
// 为什么是 C++：PX4 的模式注册走 uORB 消息 RegisterExtComponentRequest/Reply，
// 目前只有 px4_ros2_cpp 封装，Python 侧无绑定。
//
// 用法：
//   ros2 run drone_sim_cpp custom_hover                        # 只注册
//   ros2 run drone_sim_cpp custom_hover --ros-args -p auto_activate:=true
//                                                              # 注册后自动切到该模式
//   ros2 param get /custom_hover mode_id                       # 看 PX4 分配的 nav_state
//
// 许可：本文件 MIT（本仓库）；依赖的 px4_ros2_cpp 为 BSD-3-Clause，见
//      third_party/px4_ros2_interface/LICENSE。

#include <rclcpp/rclcpp.hpp>

#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/components/node_with_mode.hpp>
#include <px4_ros2/control/setpoint_types/goto.hpp>
#include <px4_ros2/odometry/local_position.hpp>

#include <Eigen/Eigen>

#include <chrono>
#include <string>

using namespace std::chrono_literals;   // NOLINT

namespace
{

// PX4 常数（核对自 PX4-Autopilot/msg/VehicleCommand.msg:110）
constexpr uint32_t kCmdSetNavState = 100001;

constexpr char kModeName[] = "Custom Hover";
constexpr char kInvalidId = -1;

}  // namespace

/**
 * 悬停模式：激活瞬间记录当前位置，之后持续下发该位置 + 固定航向。
 *
 * 为什么用 GotoSetpointType 而不是 TrajectorySetpoint：
 *   Goto 语义更严格（位置 + 可选速度/航向上限），PX4 的 goto 控制器会自己限速，
 *   不会因为单个 setpoint 跳变导致姿态剧烈变化。悬停场景下更稳。
 */
class CustomHover : public px4_ros2::ModeBase
{
public:
  explicit CustomHover(rclcpp::Node & node, const std::string & ns_prefix)
  : ModeBase(node, px4_ros2::ModeBase::Settings(kModeName, /*activate_while_disarmed=*/true), ns_prefix)
  {
    // 本仓库用 px4_msgs release/1.15（与 PX4 1.15.4 对齐），而 px4_ros2_cpp 取自
    // px4_ros2_interface release/1.16，其内置"消息兼容性检查"会因 1.16 新增字段而失败。
    // 注册真正依赖的 RegisterExtComponent* 消息在 1.15.4 里已存在，故跳过检查。
    // 以后把 px4_msgs 升到 1.16 后可删除本行。
    setSkipMessageCompatibilityCheck();

    _goto = std::make_shared<px4_ros2::GotoSetpointType>(*this);
    _local_pos = std::make_shared<px4_ros2::OdometryLocalPosition>(*this);
  }

  void onActivate() override
  {
    if (_local_pos->positionXYValid() && _local_pos->positionZValid()) {
      _hold_position = _local_pos->positionNed();
      _have_target = true;
    } else {
      _have_target = false;
    }
    _yaw = _local_pos->heading();
    RCLCPP_INFO(node().get_logger(),
                "CustomHover 激活：锁定位置 (%.2f, %.2f, %.2f) NED",
                _hold_position.x(), _hold_position.y(), _hold_position.z());
  }

  void onDeactivate() override
  {
    RCLCPP_INFO(node().get_logger(), "CustomHover 失活：交还控制权");
  }

  void updateSetpoint(float dt_s) override
  {
    (void)dt_s;
    if (!_have_target) {
      // 没有位置估计时不要乱发设定点；等下一次激活重新采样
      return;
    }
    _goto->update(_hold_position, _yaw, 1.0f, 0.5f);
  }

private:
  std::shared_ptr<px4_ros2::GotoSetpointType> _goto;
  std::shared_ptr<px4_ros2::OdometryLocalPosition> _local_pos;
  Eigen::Vector3f _hold_position{0.f, 0.f, 0.f};
  float _yaw{0.f};
  bool _have_target{false};
};

/**
 * 节点：在 NodeWithMode 基础上加一个"自动切换"能力。
 *
 * 为什么要自动切换：注册成功只是让 PX4 知道有这么一个模式，
 * 必须再发一条 VEHICLE_CMD_SET_NAV_STATE 才会真正切过去。
 * 手工在 QGC 里点也可以，但自动化验收需要能一条命令跑通。
 */
class CustomHoverNode : public rclcpp::Node
{
public:
  CustomHoverNode()
  : Node("custom_hover")
  {
    _auto_activate = declare_parameter<bool>("auto_activate", false);
    // PX4 话题命名空间：单机仿真默认 /x500_mono_cam_0/
    // （PX4 把 fmu/in|out 挂在 <model>_<id> 下；留空则用全局 /fmu/...）
    std::string ns = declare_parameter<std::string>("px4_ns", "/x500_mono_cam_0/");
    if (!ns.empty() && ns.back() != '/') {
      ns += '/';
    }
    declare_parameter<int>("mode_id", kInvalidId);      // 只读回显，供 ros2 param get

    _mode = std::make_shared<CustomHover>(*this, ns);
    if (!_mode->doRegister()) {
      throw std::runtime_error("Registration failed");
    }

    // QoS 与 PX4 侧一致：发布端 BEST_EFFORT + VOLATILE（RELIABLE 在 SHM 满时会死锁）
    rclcpp::QoS qos(rclcpp::KeepLast(10));
    qos.best_effort().durability_volatile();
    // 注意：必须用 **绝对** 话题名。相对名 "fmu/in/..." 会解析到节点命名空间下
    // （默认 /），变成全局 /fmu/in/vehicle_command，PX4 在 <model>_<id> 命名空间里收不到，
    // 表现为"注册成功、但切换模式毫无反应"（实测踩到）。
    _cmd_pub = create_publisher<px4_msgs::msg::VehicleCommand>(
        ns + "fmu/in/vehicle_command", qos);

    _timer = create_wall_timer(200ms, [this]() { tick(); });

    RCLCPP_INFO(get_logger(),
                "已向 PX4 注册外部模式「%s」；auto_activate=%s",
                kModeName, _auto_activate ? "true" : "false");
  }

private:
  void tick()
  {
    const int mode_id = _mode->id();
    if (mode_id == kInvalidId) {
      return;                                  // 还没拿到分配结果
    }
    if (!_reported) {
      set_parameter(rclcpp::Parameter("mode_id", mode_id));
      RCLCPP_INFO(get_logger(), "PX4 分配 nav_state = %d", mode_id);
      _reported = true;
    }

    if (_auto_activate) {
      if (_mode->isActive()) {
        if (!_activated_logged) {
          RCLCPP_INFO(get_logger(), "模式已激活（nav_state=%d），保持当前位置悬停", mode_id);
          _activated_logged = true;
        }
      } else {
        // 未激活就持续重发：PX4 在未解锁/刚上电时可能拒绝一次，重发能覆盖这个窗口
        send_set_nav_state(static_cast<uint8_t>(mode_id));
        if (!_sent_activate) {
          _sent_activate = true;
          RCLCPP_INFO(get_logger(), "已下发切换指令（VEHICLE_CMD_SET_NAV_STATE=%u，nav_state=%d）",
                      kCmdSetNavState, mode_id);
        }
      }
    }
  }

  void send_set_nav_state(uint8_t nav_state)
  {
    px4_msgs::msg::VehicleCommand msg{};
    msg.command = kCmdSetNavState;
    msg.param1 = static_cast<float>(nav_state);
    msg.param2 = 0.0F;                       // custom mode / 子模式
    msg.param3 = 0.0F;
    msg.target_system = 1;
    msg.target_component = 1;
    msg.source_system = 1;
    msg.source_component = 1;
    msg.from_external = true;
    msg.timestamp = static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
    _cmd_pub->publish(msg);
  }

  std::shared_ptr<CustomHover> _mode;
  bool _auto_activate{false};
  bool _reported{false};
  bool _sent_activate{false};
  bool _activated_logged{false};
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr _cmd_pub;
  rclcpp::TimerBase::SharedPtr _timer;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<CustomHoverNode>());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("custom_hover"), "启动失败：%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
