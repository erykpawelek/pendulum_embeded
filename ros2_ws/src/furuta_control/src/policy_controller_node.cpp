#include "furuta_control/policy_controller_node.hpp"

#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>

#include <cerrno>
#include <chrono>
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

  std::string error;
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

  // TODO: initialize ONNX Runtime session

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
  // TODO: release ONNX session memory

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
  while (running_) {
    int trig = link_.wait_trigger(trigger_timeout_ms_);
    if (trig == 0) {++trigger_timeouts_; continue;}
    if (trig < 0) {
      RCLCPP_ERROR(get_logger(), "wait_trigger failed (%s): stopping RT loop", std::strerror(errno));
      break;
    }

    // Placeholder command: motor disabled, zero velocity. Policy output goes here later.
    std::memset(&tx, 0, sizeof(tx));
    tx.sequence_id = ++seq;
    control_frame_seal(&tx);

    if (!link_.transfer(tx, rx) || !feedback_frame_is_valid(&rx)) {
      ++frames_bad_;
      continue;
    }
    ++frames_ok_;
    seq_lock_.fetch_add(1, std::memory_order_acq_rel);  // odd = write in progress
    latest_ = rx;
    seq_lock_.fetch_add(1, std::memory_order_acq_rel);  // even = stable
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
  msg.data = {snap.pendulum_angle, snap.motor_position, snap.pendulum_velocity,
    snap.motor_velocity};
  state_pub_->publish(msg);

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
    "ok=%u bad=%u timeouts=%u status=0x%02x seq=%u pend=%.3f arm=%.3f",
    frames_ok_.load(), frames_bad_.load(), trigger_timeouts_.load(), snap.status_flags,
    snap.sequence_id, snap.pendulum_angle, snap.motor_position);
}

}  // namespace furuta_control
