#ifndef SENTRY_QUADRUPED_CONTROL__LITE3_POLICY_HPP_
#define SENTRY_QUADRUPED_CONTROL__LITE3_POLICY_HPP_

#include <array>
#include <memory>
#include <string>

namespace sentry_quadruped_control
{

class Lite3Policy
{
public:
  static constexpr std::size_t kObservationSize = 45;
  static constexpr std::size_t kActionSize = 12;

  explicit Lite3Policy(const std::string & model_path);
  ~Lite3Policy();

  Lite3Policy(const Lite3Policy &) = delete;
  Lite3Policy & operator=(const Lite3Policy &) = delete;

  std::array<float, kActionSize> infer(
    const std::array<float, kObservationSize> & observation);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace sentry_quadruped_control

#endif  // SENTRY_QUADRUPED_CONTROL__LITE3_POLICY_HPP_
