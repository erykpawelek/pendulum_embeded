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

class PolicyControllerNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  // Explicit constructor accepting NodeOptions for parameter overrides and future composition
  explicit PolicyControllerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~PolicyControllerNode() override;

protected:
  // Transition: Unconfigured -> Inactive (declare params, load ONNX model, create pubs/subs)
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  // Transition: Inactive -> Active (enable publishers, start real-time thread)
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  // Transition: Active -> Inactive (stop real-time thread, send stop frame)
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  // Transition: Inactive -> Unconfigured (release ONNX session, reset publishers/subscribers)
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

  // Transition: Any state -> Finalized (stop motor and tear down)
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;

private:
  // Body of the real-time thread: wait for STM32 trigger -> SPI exchange -> store feedback.
  void rt_loop();
  void publish_state();

  SpiLink link_;
  SpiLink::Config link_cfg_;
  int trigger_timeout_ms_{50};
  int rt_priority_{80};
  int rt_cpu_{-1};

  // Policy inference (runs inside the RT thread, right after each SPI exchange).
  OnnxPolicy policy_;
  std::string model_path_;
  bool enable_motor_{false};          // false = dry run: policy runs, motor never enabled
  float arm_limit_rad_{6.2831853f};   // |motor_position| above this latches an emergency stop
  std::atomic<float> last_action_{0.0f};

  // Timing diagnostics (microseconds, running maxima since activation), written by the RT thread.
  std::atomic<uint32_t> infer_max_us_{0};   // one policy_.infer() call
  std::atomic<uint32_t> cycle_max_us_{0};   // trigger edge -> inference finished
  std::atomic<uint32_t> period_max_us_{0};  // time between two trigger edges (expect ~20000)

  std::thread rt_thread_;
  std::atomic<bool> running_{false};

  // Seqlock: RT thread writes, ROS timer reads, neither ever blocks.
  // shortcut: plain struct copy under seqlock is a benign race, use per-field atomics if TSAN complains.
  std::atomic<uint32_t> seq_lock_{0};
  FeedbackFrame latest_{};
  std::atomic<uint32_t> frames_ok_{0};
  std::atomic<uint32_t> frames_bad_{0};
  std::atomic<uint32_t> trigger_timeouts_{0};

  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float32MultiArray>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr state_timer_;
};

}  // namespace furuta_control
