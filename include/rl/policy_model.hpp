#pragma once

#include <Eigen/Core>
#include <string>

namespace cerebellum {
namespace rl {

class PolicyModel {
public:
    virtual ~PolicyModel() = default;

    // Load a single-file policy (MLP or single-session recurrent LSTM/GRU).
    virtual bool load(const std::string& model_path) = 0;

    // Optional: load a two-stage encoder + actor recurrent policy (e.g. LSTM encoder -> actor).
    virtual bool loadDual(const std::string& /*encoder_path*/,
                          const std::string& /*actor_path*/) {
        return false;
    }

    // Reset recurrent hidden states (called on GaitState::onEnter).
    virtual void reset() {}

    virtual bool inference(const Eigen::VectorXf& observation, Eigen::VectorXf& action) = 0;

    int getObservationDim() const;
    int getActionDim() const;

protected:
    int obs_dim_ = 0;
    int action_dim_ = 0;
};

} // namespace rl
} // namespace cerebellum
