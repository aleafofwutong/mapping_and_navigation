#include "sentry_quadruped_control/lite3_policy.hpp"

#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <stdexcept>
#include <string>

namespace sentry_quadruped_control
{

struct Lite3Policy::Impl
{
  explicit Impl(const std::string & model_path)
  : environment(ORT_LOGGING_LEVEL_WARNING, "sentry_lite3_policy"),
    session_options(),
    memory_info(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)),
    session(nullptr)
  {
    if (!std::filesystem::is_regular_file(model_path)) {
      throw std::runtime_error("Lite3 ONNX model does not exist: " + model_path);
    }

    session_options.SetIntraOpNumThreads(1);
    session_options.SetInterOpNumThreads(1);
    session_options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    session = Ort::Session(environment, model_path.c_str(), session_options);

    if (session.GetInputCount() != 1 || session.GetOutputCount() != 1) {
      throw std::runtime_error("Lite3 policy must have exactly one input and one output");
    }

    const auto input_shape = session.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    const auto output_shape = session.GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    if (input_shape.size() != 2 || input_shape.back() != static_cast<int64_t>(kObservationSize)) {
      throw std::runtime_error("Lite3 policy input is not [batch, 45]");
    }
    if (output_shape.size() != 2 || output_shape.back() != static_cast<int64_t>(kActionSize)) {
      throw std::runtime_error("Lite3 policy output is not [batch, 12]");
    }
  }

  Ort::Env environment;
  Ort::SessionOptions session_options;
  Ort::MemoryInfo memory_info;
  Ort::Session session;
};

Lite3Policy::Lite3Policy(const std::string & model_path)
: impl_(std::make_unique<Impl>(model_path))
{
  std::array<float, kObservationSize> warmup_observation{};
  (void)infer(warmup_observation);
}

Lite3Policy::~Lite3Policy() = default;

std::array<float, Lite3Policy::kActionSize> Lite3Policy::infer(
  const std::array<float, kObservationSize> & observation)
{
  std::array<int64_t, 2> input_shape{1, static_cast<int64_t>(kObservationSize)};
  auto input = Ort::Value::CreateTensor<float>(
    impl_->memory_info,
    const_cast<float *>(observation.data()),
    observation.size(),
    input_shape.data(),
    input_shape.size());

  constexpr std::array<const char *, 1> input_names{"obs"};
  constexpr std::array<const char *, 1> output_names{"actions"};
  auto outputs = impl_->session.Run(
    Ort::RunOptions{nullptr},
    input_names.data(),
    &input,
    input_names.size(),
    output_names.data(),
    output_names.size());

  if (outputs.size() != 1 || !outputs.front().IsTensor()) {
    throw std::runtime_error("Lite3 policy returned an invalid output tensor");
  }
  const auto count = outputs.front().GetTensorTypeAndShapeInfo().GetElementCount();
  if (count != kActionSize) {
    throw std::runtime_error("Lite3 policy returned an unexpected action count");
  }

  const float * data = outputs.front().GetTensorData<float>();
  std::array<float, kActionSize> action{};
  std::copy_n(data, action.size(), action.begin());
  return action;
}

}  // namespace sentry_quadruped_control
