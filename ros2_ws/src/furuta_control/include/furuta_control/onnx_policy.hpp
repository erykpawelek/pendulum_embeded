#pragma once

#include <array>
#include <memory>
#include <string>

#include <onnxruntime_cxx_api.h>

namespace furuta_control
{

// Wraps the exported PPO actor (training/export_to_onnx.py).
// Graph contract: input "raw_obs" [1,5] float, output "target_vel" [1,1] float.
// Observation normalisation and action clipping are baked into the graph, so the caller
// passes raw physical values:
//   [sin(pendulum_angle), cos(pendulum_angle), pendulum_vel, motor_pos, motor_vel]
// infer() is real-time safe after load(): fixed buffers, pre-allocated output tensor,
// single thread, no spinning.
class OnnxPolicy
{
public:
  static constexpr int kObsDim = 5;  // must match the training observation

  // Loads the model, checks tensor names/shape, runs warm-up inferences (call before the RT loop).
  bool load(const std::string & model_path, std::string & error);

  // One inference: RT-safe, ~0.3 ms measured on the Pi. False on a runtime error or non-finite output.
  bool infer(const std::array<float, kObsDim> & obs, float & target_velocity);

private:
  // ORT environment and session; the tensors below wrap the fixed buffers (no allocation per call)
  Ort::Env env_{ORT_LOGGING_LEVEL_WARNING, "furuta_policy"};
  std::unique_ptr<Ort::Session> session_;
  std::array<float, kObsDim> in_buf_{};
  std::array<float, 1> out_buf_{};
  Ort::Value in_tensor_{nullptr};
  Ort::Value out_tensor_{nullptr};
};

}  // namespace furuta_control
