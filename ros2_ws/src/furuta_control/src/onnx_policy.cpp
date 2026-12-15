#include "furuta_control/onnx_policy.hpp"

#include <cmath>

namespace furuta_control
{

namespace
{
constexpr const char * kInputName = "raw_obs";
constexpr const char * kOutputName = "target_vel";
}  // namespace

bool OnnxPolicy::load(const std::string & model_path, std::string & error)
{
  try {
    // --- Session options: deterministic and RT friendly (one thread, no spinning)
    Ort::SessionOptions opts;
    opts.SetIntraOpNumThreads(1);
    opts.SetInterOpNumThreads(1);
    opts.SetExecutionMode(ORT_SEQUENTIAL);
    opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    // No busy-waiting worker threads: they would steal CPU from the RT core.
    opts.AddConfigEntry("session.intra_op.allow_spinning", "0");

    session_ = std::make_unique<Ort::Session>(env_, model_path.c_str(), opts);

    // --- Validate the model against the export contract (training/export_to_onnx.py)
    Ort::AllocatorWithDefaultOptions alloc;
    if (session_->GetInputCount() != 1 || session_->GetOutputCount() != 1) {
      error = "model must have exactly 1 input and 1 output";
      return false;
    }
    auto in_name = session_->GetInputNameAllocated(0, alloc);
    auto out_name = session_->GetOutputNameAllocated(0, alloc);
    if (std::string(in_name.get()) != kInputName || std::string(out_name.get()) != kOutputName) {
      error = std::string("expected input '") + kInputName + "' and output '" + kOutputName +
        "', got '" + in_name.get() + "' / '" + out_name.get() + "'";
      return false;
    }
    auto in_shape = session_->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    if (in_shape.size() != 2 || in_shape[1] != kObsDim) {
      error = "model input must have shape [batch, " + std::to_string(kObsDim) + "]";
      return false;
    }

    // Tensors wrap our fixed buffers: no allocation in infer().
    Ort::MemoryInfo mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    const int64_t in_dims[2] = {1, kObsDim};
    const int64_t out_dims[2] = {1, 1};
    in_tensor_ = Ort::Value::CreateTensor<float>(
      mem, in_buf_.data(), in_buf_.size(), in_dims, 2);
    out_tensor_ = Ort::Value::CreateTensor<float>(
      mem, out_buf_.data(), out_buf_.size(), out_dims, 2);

    // Warm-up: first runs allocate internal arenas, do it now, not in the RT loop.
    float dummy;
    for (int i = 0; i < 10; ++i) {
      if (!infer(in_buf_, dummy)) {
        error = "warm-up inference failed";
        return false;
      }
    }
  } catch (const Ort::Exception & e) {
    error = e.what();
    return false;
  }
  return true;
}

bool OnnxPolicy::infer(const std::array<float, kObsDim> & obs, float & target_velocity)
{
  in_buf_ = obs;  // tensors wrap in_buf_ / out_buf_, so copying here feeds the model
  const char * in_names[] = {kInputName};
  const char * out_names[] = {kOutputName};
  try {
    session_->Run(Ort::RunOptions{nullptr}, in_names, &in_tensor_, 1, out_names, &out_tensor_, 1);
  } catch (const Ort::Exception &) {
    return false;
  }
  if (!std::isfinite(out_buf_[0])) {return false;}
  target_velocity = out_buf_[0];
  return true;
}

}  // namespace furuta_control
