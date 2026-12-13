#pragma once

#include <array>
#include <atomic>
#include <string>
#include <thread>
#include <cstdint>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

#include "furuta_control/shared_interface/spi_interface.h"
#include "furuta_control/onnx_policy.hpp"
#include "furuta_control/spi_link.hpp"

namespace furuta_control
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

// Lifecycle node with two execution contexts:
//   * executor thread: lifecycle transitions, parameters, /state publisher (not real time)
//   * RT thread (rt_loop): STM32 trigger -> SPI exchange -> ONNX inference (real time)
// The two share only atomics and a seqlock, never a mutex.
class PolicyControllerNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  // Declares parameters only; no resources are acquired here
  explicit PolicyControllerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~PolicyControllerNode() override;

protected:
  // Unconfigured -> Inactive: read params, load ONNX model, open SPI/GPIO, mlockall, create publisher
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  // Inactive -> Active: start the RT thread
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  // Active -> Inactive: stop + join the RT thread, send one stop frame
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  // Inactive -> Unconfigured: close SPI/GPIO, drop publisher and timer, munlockall
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

  // Any -> Finalized: stop + join the RT thread (STM32 watchdog stops the motor)
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;

private:
  void rt_loop();        // RT thread body, see the stage list at its definition
  void publish_state();  // executor-thread timer: /state + periodic log

  // --- SPI link and trigger line (used only by the RT thread after activation)
  SpiLink link_;
  SpiLink::Config link_cfg_;
  int trigger_timeout_ms_{50};

  // --- RT thread scheduling (rt_cpu_ = -1: no CPU pinning)
  int rt_priority_{80};
  int rt_cpu_{-1};

  // --- Policy and safety settings (read-only while the RT thread runs)
  OnnxPolicy policy_;
  std::string model_path_;
  bool enable_motor_{false};          // false = dry run: policy runs, motor never enabled
  float arm_limit_rad_{6.2831853f};   // |motor_position| above this latches an emergency stop
  std::atomic<float> last_action_{0.0f};  // latest policy output, RT thread -> /state

  // --- Timing diagnostics, RT thread -> log (microseconds, running maxima since activation)
  std::atomic<uint32_t> infer_max_us_{0};   // one policy_.infer() call
  std::atomic<uint32_t> cycle_max_us_{0};   // trigger edge -> inference finished
  std::atomic<uint32_t> period_max_us_{0};  // time between two trigger edges (expect ~20000)

  // --- RT thread lifetime. running_ false = stop request (or the loop ended by itself)
  std::thread rt_thread_;
  std::atomic<bool> running_{false};

  // --- Latest feedback handoff. Seqlock: RT thread writes, ROS timer reads, neither blocks.
  // shortcut: plain struct copy under seqlock is a benign race, use per-field atomics if TSAN complains.
  std::atomic<uint32_t> seq_lock_{0};
  FeedbackFrame latest_{};
  // Link counters (RT thread writes, log reads)
  std::atomic<uint32_t> frames_ok_{0};
  std::atomic<uint32_t> frames_bad_{0};
  std::atomic<uint32_t> trigger_timeouts_{0};

  // --- ROS telemetry (executor thread only)
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float32MultiArray>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr state_timer_;
};

}  // namespace furuta_control
