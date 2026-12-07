#include "furuta_control/policy_controller_node.hpp"

#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>

#include <cerrno>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>

namespace furuta_control
{

PolicyControllerNode::PolicyControllerNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("policy_controller_node", options)
{
  // Keep the constructor lightweight; defer resource allocation to on_configure()
  // Parameters are declared once here (they stay declared across configure/cleanup cycles)
  declare_parameter("spi_device", link_cfg_.spi_device);
  declare_parameter("spi_speed_hz", static_cast<int>(link_cfg_.spi_speed_hz));
  declare_parameter("gpio_chip", link_cfg_.gpio_chip);
  declare_parameter("trigger_line", static_cast<int>(link_cfg_.trigger_line));
  declare_parameter("trigger_timeout_ms", trigger_timeout_ms_);
  declare_parameter("rt_priority", rt_priority_);
  declare_parameter("rt_cpu", rt_cpu_);
  declare_parameter("model_path", std::string("models/furuta_policy.onnx"));
  declare_parameter("enable_motor", false);
  declare_parameter("arm_limit_rad", static_cast<double>(arm_limit_rad_));

  RCLCPP_INFO(get_logger(), "PolicyControllerNode constructed (Unconfigured).");
}

PolicyControllerNode::~PolicyControllerNode()
{
  // Ctrl+C ends spin() without any lifecycle transition. A joinable std::thread destroyed
  // here would call std::terminate, so stop and join the RT loop, then send the stop frame.
  running_ = false;
  if (rt_thread_.joinable()) {
    rt_thread_.join();
    ControlFrame stop;
    FeedbackFrame ignored;
    control_frame_make_stop(&stop, 0);
    link_.transfer(stop, ignored);
  }
}

CallbackReturn PolicyControllerNode::on_configure(const rclcpp_lifecycle::State & previous_state)
{
  (void)previous_state;
  RCLCPP_INFO(get_logger(), "Configuring PolicyControllerNode...");

  link_cfg_.spi_device = get_parameter("spi_device").as_string();
  link_cfg_.spi_speed_hz = static_cast<uint32_t>(get_parameter("spi_speed_hz").as_int());
  link_cfg_.gpio_chip = get_parameter("gpio_chip").as_string();
  link_cfg_.trigger_line = static_cast<unsigned>(get_parameter("trigger_line").as_int());
  trigger_timeout_ms_ = static_cast<int>(get_parameter("trigger_timeout_ms").as_int());
  rt_priority_ = static_cast<int>(get_parameter("rt_priority").as_int());
  rt_cpu_ = static_cast<int>(get_parameter("rt_cpu").as_int());
  model_path_ = get_parameter("model_path").as_string();
  enable_motor_ = get_parameter("enable_motor").as_bool();
  arm_limit_rad_ = static_cast<float>(get_parameter("arm_limit_rad").as_double());

  std::string error;
  if (!policy_.load(model_path_, error)) {
    RCLCPP_ERROR(get_logger(), "Loading ONNX model '%s' failed: %s", model_path_.c_str(),
      error.c_str());
    return CallbackReturn::FAILURE;
  }
  RCLCPP_INFO(get_logger(), "ONNX model loaded: %s (motor %s)", model_path_.c_str(),
    enable_motor_ ? "ENABLED" : "disabled, dry run");

  if (!link_.open(link_cfg_, error)) {
    RCLCPP_ERROR(get_logger(), "SPI link open failed: %s", error.c_str());
    return CallbackReturn::FAILURE;
  }

  // Lock all pages so the RT thread never takes a page fault. Needs RLIMIT_MEMLOCK / root.
  if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
    RCLCPP_WARN(get_logger(), "mlockall failed: %s", std::strerror(errno));
  }

  state_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("state", 10);
  state_timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {publish_state();});

  return CallbackReturn::SUCCESS;
}

CallbackReturn PolicyControllerNode::on_activate(const rclcpp_lifecycle::State & previous_state)
{
  RCLCPP_INFO(get_logger(), "Activating PolicyControllerNode...");

  // Base class call automatically activates all managed LifecyclePublishers
  LifecycleNode::on_activate(previous_state);

  running_ = true;
  rt_thread_ = std::thread(&PolicyControllerNode::rt_loop, this);

  return CallbackReturn::SUCCESS;
}

CallbackReturn PolicyControllerNode::on_deactivate(const rclcpp_lifecycle::State & previous_state)
{
  RCLCPP_INFO(get_logger(), "Deactivating PolicyControllerNode...");

  running_ = false;
  if (rt_thread_.joinable()) {rt_thread_.join();}

  // Best effort stop frame so the motor halts before we go silent.
  ControlFrame stop;
  FeedbackFrame ignored;
  control_frame_make_stop(&stop, 0);
  link_.transfer(stop, ignored);

  // Base class call automatically deactivates all managed LifecyclePublishers
  LifecycleNode::on_deactivate(previous_state);

  return CallbackReturn::SUCCESS;
}

CallbackReturn PolicyControllerNode::on_cleanup(const rclcpp_lifecycle::State & previous_state)
{
  (void)previous_state;
  RCLCPP_INFO(get_logger(), "Cleaning up PolicyControllerNode...");

  state_timer_.reset();
  state_pub_.reset();
  link_.close();
  munlockall();

  return CallbackReturn::SUCCESS;
}

CallbackReturn PolicyControllerNode::on_shutdown(const rclcpp_lifecycle::State & previous_state)
{
  (void)previous_state;
  RCLCPP_INFO(get_logger(), "Shutting down PolicyControllerNode...");

  // Even if this never runs (crash, kill -9) the STM32 watchdog stops the motor
  // after SPI_WATCHDOG_TIMEOUT_MS.
  running_ = false;
  if (rt_thread_.joinable()) {rt_thread_.join();}

  return CallbackReturn::SUCCESS;
}

void PolicyControllerNode::rt_loop()
{
  sched_param sp{};
  sp.sched_priority = rt_priority_;
  if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
    RCLCPP_WARN(get_logger(), "SCHED_FIFO %d failed (%s): running with normal priority",
      rt_priority_, std::strerror(errno));
  }
  if (rt_cpu_ >= 0) {
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(rt_cpu_, &set);
    if (pthread_setaffinity_np(pthread_self(), sizeof(set), &set) != 0) {
      RCLCPP_WARN(get_logger(), "pin to CPU %d failed", rt_cpu_);
    }
  }

  uint16_t seq = 0;
  ControlFrame tx;
  FeedbackFrame rx;
  // Full duplex: the command sent in exchange k is computed from the feedback of exchange k-1.
  // This is the same 1-step action delay the policy was trained with.
  float cmd_vel = 0.0f;
  bool cmd_enable = false;
  bool estop = false;  // latched until the node leaves Active
  using Clock = std::chrono::steady_clock;
  const auto us = [](Clock::duration d) {
      return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::microseconds>(d).count());
    };
  uint32_t infer_max = 0, cycle_max = 0, period_max = 0;
  Clock::time_point prev_edge{};
  while (running_) {
    int trig = link_.wait_trigger(trigger_timeout_ms_);
    if (trig == 0) {++trigger_timeouts_; continue;}
    if (trig < 0) {
      RCLCPP_ERROR(get_logger(), "wait_trigger failed (%s): stopping RT loop", std::strerror(errno));
      break;
    }

    const auto t_edge = Clock::now();
    if (prev_edge.time_since_epoch().count() != 0) {
      period_max = std::max(period_max, us(t_edge - prev_edge));
      period_max_us_.store(period_max, std::memory_order_relaxed);
    }
    prev_edge = t_edge;

    std::memset(&tx, 0, sizeof(tx));
    tx.sequence_id = ++seq;
    if (estop) {
      tx.command_flags = CMD_FLAG_EMERGENCY_STOP;
    } else if (cmd_enable) {
      tx.command_flags = CMD_FLAG_ENABLE_MOTOR;
      tx.target_velocity = cmd_vel;
    }
    control_frame_seal(&tx);

    if (!link_.transfer(tx, rx) || !feedback_frame_is_valid(&rx)) {
      ++frames_bad_;
      cmd_vel = 0.0f;  // never act on unknown state
      cmd_enable = false;
      continue;
    }
    ++frames_ok_;
    seq_lock_.fetch_add(1, std::memory_order_acq_rel);  // odd = write in progress
    latest_ = rx;
    seq_lock_.fetch_add(1, std::memory_order_release);  // even = stable

    // Software arm limit (the simulation terminates at |arm| > 2*pi; real cables do not like it)
    if (std::fabs(rx.motor_position) > arm_limit_rad_ && !estop) {
      estop = true;
      RCLCPP_ERROR(get_logger(), "arm limit exceeded (%.2f rad): emergency stop latched",
        rx.motor_position);
    }

    const bool healthy = (rx.status_flags & STATUS_FLAG_ENCODER_READY) &&
      !(rx.status_flags & (STATUS_FLAG_FAULT | STATUS_FLAG_WATCHDOG_TRIPPED));

    float action = 0.0f;
    const std::array<float, OnnxPolicy::kObsDim> obs = {
      std::sin(rx.pendulum_angle), std::cos(rx.pendulum_angle), rx.pendulum_velocity,
      rx.motor_position, rx.motor_velocity};
    const auto t_infer = Clock::now();
    const bool infer_ok = healthy && !estop && policy_.infer(obs, action);
    const auto t_done = Clock::now();
    infer_max = std::max(infer_max, us(t_done - t_infer));
    cycle_max = std::max(cycle_max, us(t_done - t_edge));
    infer_max_us_.store(infer_max, std::memory_order_relaxed);
    cycle_max_us_.store(cycle_max, std::memory_order_relaxed);
    if (!infer_ok) {
      action = 0.0f;
      cmd_enable = false;
    } else {
      cmd_enable = enable_motor_;
    }
    cmd_vel = action;
    last_action_.store(action, std::memory_order_relaxed);
  }
  running_ = false;
}

void PolicyControllerNode::publish_state()
{
  if (!state_pub_ || !state_pub_->is_activated()) {return;}

  // The RT loop ends by itself after a fatal link error: leave Active (on_deactivate joins
  // the finished thread and sends the stop frame). Safe here: lifecycle transitions and this
  // timer run on the same single-threaded executor, so they never interleave.
  if (!running_) {
    RCLCPP_ERROR(get_logger(), "RT loop stopped unexpectedly, deactivating node");
    deactivate();
    return;
  }

  FeedbackFrame snap;
  uint32_t s0;
  uint32_t s1;
  do {
    s0 = seq_lock_.load(std::memory_order_acquire);
    snap = latest_;
    // Keeps the copy above from being reordered after the second counter read (ARM)
    std::atomic_thread_fence(std::memory_order_acquire);
    s1 = seq_lock_.load(std::memory_order_relaxed);
  } while (s0 != s1 || (s0 & 1u));

  std_msgs::msg::Float32MultiArray msg;
  // [pendulum_angle, motor_position, pendulum_vel, motor_vel, policy_target_vel]
  msg.data = {snap.pendulum_angle, snap.motor_position, snap.pendulum_velocity,
    snap.motor_velocity, last_action_.load(std::memory_order_relaxed)};
  state_pub_->publish(msg);

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
    "ok=%u bad=%u timeouts=%u status=0x%02x seq=%u pend=%.3f arm=%.3f act=%.2f infer_max=%uus cycle_max=%uus period_max=%uus",
    frames_ok_.load(), frames_bad_.load(), trigger_timeouts_.load(), snap.status_flags,
    snap.sequence_id, snap.pendulum_angle, snap.motor_position,
    last_action_.load(std::memory_order_relaxed), infer_max_us_.load(), cycle_max_us_.load(),
    period_max_us_.load());
}

}  // namespace furuta_control
