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
  // Constructor only declares parameters (defaults); resources are acquired in on_configure().
  // SPI link (-> SpiLink::Config)
  declare_parameter("spi_device", link_cfg_.spi_device);
  declare_parameter("spi_speed_hz", static_cast<int>(link_cfg_.spi_speed_hz));
  declare_parameter("gpio_chip", link_cfg_.gpio_chip);
  declare_parameter("trigger_line", static_cast<int>(link_cfg_.trigger_line));
  declare_parameter("trigger_timeout_ms", trigger_timeout_ms_);  // max wait for one trigger edge
  // RT thread scheduling
  declare_parameter("rt_priority", rt_priority_);
  declare_parameter("rt_cpu", rt_cpu_);
  // Policy and safety
  declare_parameter("model_path", std::string("models/furuta_policy.onnx"));
  declare_parameter("enable_motor", false);  // false = dry run, ENABLE is never sent
  declare_parameter("arm_limit_rad", static_cast<double>(arm_limit_rad_));

  RCLCPP_INFO(get_logger(), "PolicyControllerNode constructed (Unconfigured).");
}

PolicyControllerNode::~PolicyControllerNode()
{
  // Safety net for Ctrl+C (no lifecycle transition runs): a joinable std::thread would
  // call std::terminate, so stop + join the RT thread, then send one stop frame.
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

  // 1. Read parameters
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

  // 2. Load the ONNX policy (fails here, not in the RT loop)
  std::string error;
  if (!policy_.load(model_path_, error)) {
    RCLCPP_ERROR(get_logger(), "Loading ONNX model '%s' failed: %s", model_path_.c_str(),
      error.c_str());
    return CallbackReturn::FAILURE;
  }
  RCLCPP_INFO(get_logger(), "ONNX model loaded: %s (motor %s)", model_path_.c_str(),
    enable_motor_ ? "ENABLED" : "disabled, dry run");

  // 3. Open spidev + trigger GPIO
  if (!link_.open(link_cfg_, error)) {
    RCLCPP_ERROR(get_logger(), "SPI link open failed: %s", error.c_str());
    return CallbackReturn::FAILURE;
  }

  // 4. Lock memory: no page faults in the RT thread (needs RLIMIT_MEMLOCK; failure only warns)
  if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
    RCLCPP_WARN(get_logger(), "mlockall failed: %s", std::strerror(errno));
  }

  // 5. ROS-side telemetry: /state published by a 50 Hz timer on the executor thread, not the RT thread
  state_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("state", 10);
  state_timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {publish_state();});

  return CallbackReturn::SUCCESS;
}

CallbackReturn PolicyControllerNode::on_activate(const rclcpp_lifecycle::State & previous_state)
{
  RCLCPP_INFO(get_logger(), "Activating PolicyControllerNode...");

  LifecycleNode::on_activate(previous_state);  // activates the managed publishers

  // Start the RT thread: from now on every STM32 trigger runs one control cycle
  running_ = true;
  rt_thread_ = std::thread(&PolicyControllerNode::rt_loop, this);

  return CallbackReturn::SUCCESS;
}

CallbackReturn PolicyControllerNode::on_deactivate(const rclcpp_lifecycle::State & previous_state)
{
  RCLCPP_INFO(get_logger(), "Deactivating PolicyControllerNode...");

  // Stop the RT thread first (it owns the SPI link), then send one stop frame
  running_ = false;
  if (rt_thread_.joinable()) {rt_thread_.join();}

  // Best effort: ignore the reply, the STM32 watchdog covers a lost frame
  ControlFrame stop;
  FeedbackFrame ignored;
  control_frame_make_stop(&stop, 0);
  link_.transfer(stop, ignored);

  // deactivates the managed publishers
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

  // No stop frame here: if this never runs (crash, kill -9) the STM32 watchdog stops the
  // motor after SPI_WATCHDOG_TIMEOUT_MS anyway.
  running_ = false;
  if (rt_thread_.joinable()) {rt_thread_.join();}

  return CallbackReturn::SUCCESS;
}

// RT thread body. One iteration = one 20 ms control cycle, started by the STM32 trigger:
//   [1] wait for trigger  [2] SPI exchange  [3] hand feedback to ROS  [4] safety checks
//   [5] policy inference  [6] stage the command that goes out in the NEXT exchange
// Rules inside the loop: no allocation, no locks, no logging except on the error path.
void PolicyControllerNode::rt_loop()
{
  // --- Thread setup: real-time priority and (optional) CPU pinning. Failure only warns.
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

  // --- Loop state (all local to the RT thread)
  uint16_t seq = 0;
  ControlFrame tx;
  FeedbackFrame rx;
  // Command staged for the next exchange. SPI is full duplex, so the command sent in
  // exchange k comes from the feedback of exchange k-1 (the 1-step delay used in training).
  float cmd_vel = 0.0f;
  bool cmd_enable = false;
  bool estop = false;  // latched until the node leaves Active
  // --- Timing diagnostics (running maxima, published to the log)
  using Clock = std::chrono::steady_clock;
  const auto us = [](Clock::duration d) {
      return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::microseconds>(d).count());
    };
  uint32_t infer_max = 0, cycle_max = 0, period_max = 0;
  Clock::time_point prev_edge{};
  while (running_) {
    // [1] WAIT: block until the STM32 raises the trigger (timeout lets us notice running_=false)
    int trig = link_.wait_trigger(trigger_timeout_ms_);
    if (trig == 0) {++trigger_timeouts_; continue;}
    if (trig < 0) {
      RCLCPP_ERROR(get_logger(), "wait_trigger failed (%s): stopping RT loop", std::strerror(errno));
      break;
    }

    // Timing: period between edges (expect ~20000 us)
    const auto t_edge = Clock::now();
    if (prev_edge.time_since_epoch().count() != 0) {
      period_max = std::max(period_max, us(t_edge - prev_edge));
      period_max_us_.store(period_max, std::memory_order_relaxed);
    }
    prev_edge = t_edge;

    // [2] EXCHANGE: build the frame from the staged command and clock it over SPI.
    // E-stop has priority over everything; no ENABLE means the motor stays off.
    std::memset(&tx, 0, sizeof(tx));
    tx.sequence_id = ++seq;
    if (estop) {
      tx.command_flags = CMD_FLAG_EMERGENCY_STOP;
    } else if (cmd_enable) {
      tx.command_flags = CMD_FLAG_ENABLE_MOTOR;
      tx.target_velocity = cmd_vel;
    }
    control_frame_seal(&tx);

    // Bad/short frame (CRC, sync): stage a stop command and skip inference, never act on unknown state
    if (!link_.transfer(tx, rx) || !feedback_frame_is_valid(&rx)) {
      ++frames_bad_;
      cmd_vel = 0.0f;
      cmd_enable = false;
      continue;
    }
    // [3] PUBLISH TO ROS SIDE: lock-free seqlock write (odd counter = write in progress)
    ++frames_ok_;
    seq_lock_.fetch_add(1, std::memory_order_acq_rel);
    latest_ = rx;
    seq_lock_.fetch_add(1, std::memory_order_release);  // even = stable

    // [4] SAFETY: arm limit (simulation ends episodes at |arm| > 2*pi) -> latched emergency stop
    if (std::fabs(rx.motor_position) > arm_limit_rad_ && !estop) {
      estop = true;
      RCLCPP_ERROR(get_logger(), "arm limit exceeded (%.2f rad): emergency stop latched",
        rx.motor_position);
    }

    // STM32 must report encoders OK and no fault / tripped watchdog
    const bool healthy = (rx.status_flags & STATUS_FLAG_ENCODER_READY) &&
      !(rx.status_flags & (STATUS_FLAG_FAULT | STATUS_FLAG_WATCHDOG_TRIPPED));

    // [5] INFERENCE: observation order must match training: [sin, cos, pend_vel, arm_pos, arm_vel]
    float action = 0.0f;
    const std::array<float, OnnxPolicy::kObsDim> obs = {
      std::sin(rx.pendulum_angle), std::cos(rx.pendulum_angle), rx.pendulum_velocity,
      rx.motor_position, rx.motor_velocity};
    const auto t_infer = Clock::now();  // timing: infer only / trigger->done
    const bool infer_ok = healthy && !estop && policy_.infer(obs, action);
    const auto t_done = Clock::now();
    infer_max = std::max(infer_max, us(t_done - t_infer));
    cycle_max = std::max(cycle_max, us(t_done - t_edge));
    infer_max_us_.store(infer_max, std::memory_order_relaxed);
    cycle_max_us_.store(cycle_max, std::memory_order_relaxed);
    // [6] STAGE: unhealthy / e-stop / inference error -> zero and disabled;
    // otherwise ENABLE only when enable_motor is set (dry run keeps the motor off)
    if (!infer_ok) {
      action = 0.0f;
      cmd_enable = false;
    } else {
      cmd_enable = enable_motor_;
    }
    cmd_vel = action;
    last_action_.store(action, std::memory_order_relaxed);
  }
  running_ = false;  // also tells publish_state() the loop ended
}

// Executor-thread timer (50 Hz): reads RT-thread data and publishes /state + a log line every 2 s.
void PolicyControllerNode::publish_state()
{
  if (!state_pub_ || !state_pub_->is_activated()) {return;}

  // RT loop died on a fatal link error: leave Active (on_deactivate joins the thread and sends
  // the stop frame). Safe: transitions and this timer share one single-threaded executor.
  if (!running_) {
    RCLCPP_ERROR(get_logger(), "RT loop stopped unexpectedly, deactivating node");
    deactivate();
    return;
  }

  // Seqlock read: retry while a write is in progress (odd) or the counter changed during the copy
  FeedbackFrame snap;
  uint32_t s0;
  uint32_t s1;
  do {
    s0 = seq_lock_.load(std::memory_order_acquire);
    snap = latest_;
    // Stops the CPU from moving the copy after the second counter read (ARM reorders)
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
