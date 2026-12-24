#pragma once

#include "rl/policy_model.hpp"

#include <memory>
#include <string>

namespace cerebellum {
namespace rl {

// Config-driven ONNX Runtime C++ policy backend.
// - Auto-probes input/output and recurrent hidden-state shapes from the ONNX graph.
// - Supports both single-file MLP/recurrent policies (load) and two-stage
//   Encoder+Actor LSTM policies (loadDual).
// - Performs a zero-input startup dry-run self-check inside load()/loadDual()
//   so dimension/graph mismatches fail immediately before enabling hardware.
class OnnxPolicy : public PolicyModel {
public:
    OnnxPolicy();
    ~OnnxPolicy() override;

    OnnxPolicy(const OnnxPolicy&) = delete;
    OnnxPolicy& operator=(const OnnxPolicy&) = delete;

    bool load(const std::string& model_path) override;
    bool loadDual(const std::string& encoder_path,
                  const std::string& actor_path) override;
    void reset() override;
    bool inference(const Eigen::VectorXf& observation, Eigen::VectorXf& action) override;

    static bool isAvailable();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace rl
} // namespace cerebellum
