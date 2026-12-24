#include "rl/onnx_policy.hpp"

#include <algorithm>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <vector>

#ifdef CEREBELLUM_HAS_ONNXRUNTIME
#include <onnxruntime_cxx_api.h>
#endif

namespace cerebellum {
namespace rl {

#ifdef CEREBELLUM_HAS_ONNXRUNTIME

namespace {

size_t shapeNumel(const std::vector<int64_t>& shape) {
    size_t n = 1;
    for (int64_t d : shape) {
        n *= static_cast<size_t>(d > 0 ? d : 1);
    }
    return n;
}

std::vector<int64_t> sanitizeShape(std::vector<int64_t> shape) {
    for (auto& d : shape) {
        if (d < 0) d = 1;  // Fix dynamic batch/sequence dim to 1 for real-time inference
    }
    return shape;
}

struct SessionIO {
    std::vector<std::string> in_names_storage;
    std::vector<std::string> out_names_storage;
    std::vector<const char*> in_names;
    std::vector<const char*> out_names;
    std::vector<std::vector<int64_t>> in_shapes;
    std::vector<std::vector<int64_t>> out_shapes;

    void probe(Ort::Session& session) {
        Ort::AllocatorWithDefaultOptions alloc;
        const size_t n_in = session.GetInputCount();
        const size_t n_out = session.GetOutputCount();

        in_names_storage.resize(n_in);
        in_names.resize(n_in);
        in_shapes.resize(n_in);
        for (size_t i = 0; i < n_in; ++i) {
            auto nm = session.GetInputNameAllocated(i, alloc);
            in_names_storage[i] = nm.get();
            in_names[i] = in_names_storage[i].c_str();
            in_shapes[i] = sanitizeShape(
                session.GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
        }

        out_names_storage.resize(n_out);
        out_names.resize(n_out);
        out_shapes.resize(n_out);
        for (size_t i = 0; i < n_out; ++i) {
            auto nm = session.GetOutputNameAllocated(i, alloc);
            out_names_storage[i] = nm.get();
            out_names[i] = out_names_storage[i].c_str();
            out_shapes[i] = sanitizeShape(
                session.GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
        }
    }
};

} // namespace

struct OnnxPolicy::Impl {
    Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "cerebellum_onnx"};
    Ort::SessionOptions session_opts;
    Ort::MemoryInfo mem_info{Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)};

    std::unique_ptr<Ort::Session> encoder_session;
    std::unique_ptr<Ort::Session> actor_session;
    SessionIO enc_io;
    SessionIO act_io;

    bool dual_mode = false;
    bool loaded = false;

    std::vector<float> obs_buf;
    std::vector<float> latent_buf;
    std::vector<std::vector<float>> enc_state_bufs;  // recurrent states for encoder (inputs 1..k)
    std::vector<std::vector<float>> act_state_bufs;  // recurrent states for actor

    Impl() {
        session_opts.SetIntraOpNumThreads(1);
        session_opts.SetInterOpNumThreads(1);
        session_opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    }

    Ort::Value makeTensor(std::vector<float>& buf, const std::vector<int64_t>& shape) const {
        return Ort::Value::CreateTensor<float>(
            mem_info, buf.data(), buf.size(), shape.data(), shape.size());
    }

    void resetStates() {
        for (auto& b : enc_state_bufs) std::fill(b.begin(), b.end(), 0.0f);
        for (auto& b : act_state_bufs) std::fill(b.begin(), b.end(), 0.0f);
    }
};

OnnxPolicy::OnnxPolicy() : impl_(std::make_unique<Impl>()) {}
OnnxPolicy::~OnnxPolicy() = default;

bool OnnxPolicy::isAvailable() { return true; }

bool OnnxPolicy::load(const std::string& model_path) {
    impl_->loaded = false;
    impl_->dual_mode = false;
    try {
        impl_->encoder_session.reset();
        impl_->actor_session =
            std::make_unique<Ort::Session>(impl_->env, model_path.c_str(), impl_->session_opts);
        impl_->act_io.probe(*impl_->actor_session);

        if (impl_->act_io.in_shapes.empty() || impl_->act_io.out_shapes.empty()) {
            std::cerr << "OnnxPolicy: model has no inputs or outputs: " << model_path << std::endl;
            return false;
        }

        obs_dim_ = static_cast<int>(shapeNumel(impl_->act_io.in_shapes[0]));
        action_dim_ = static_cast<int>(shapeNumel(impl_->act_io.out_shapes[0]));
        impl_->obs_buf.assign(static_cast<size_t>(obs_dim_), 0.0f);

        // Additional inputs (index 1..N-1) are treated as recurrent hidden/cell states (h0, c0, ...).
        const size_t n_states = impl_->act_io.in_shapes.size() - 1;
        impl_->act_state_bufs.resize(n_states);
        for (size_t i = 0; i < n_states; ++i) {
            impl_->act_state_bufs[i].assign(shapeNumel(impl_->act_io.in_shapes[i + 1]), 0.0f);
        }

        impl_->loaded = true;

        // Zero-input startup dry-run self-check
        Eigen::VectorXf dummy_obs = Eigen::VectorXf::Zero(obs_dim_);
        Eigen::VectorXf dummy_act;
        if (!inference(dummy_obs, dummy_act)) {
            impl_->loaded = false;
            return false;
        }
        reset();
        std::cout << "OnnxPolicy: loaded '" << model_path << "' (obs=" << obs_dim_
                  << ", act=" << action_dim_ << ", recurrent_states=" << n_states << ")"
                  << std::endl;
        return true;
    } catch (const std::exception& e) {
        std::cerr << "OnnxPolicy: failed to load '" << model_path << "': " << e.what() << std::endl;
        impl_->loaded = false;
        return false;
    }
}

bool OnnxPolicy::loadDual(const std::string& encoder_path, const std::string& actor_path) {
    impl_->loaded = false;
    impl_->dual_mode = true;
    try {
        impl_->encoder_session =
            std::make_unique<Ort::Session>(impl_->env, encoder_path.c_str(), impl_->session_opts);
        impl_->actor_session =
            std::make_unique<Ort::Session>(impl_->env, actor_path.c_str(), impl_->session_opts);

        impl_->enc_io.probe(*impl_->encoder_session);
        impl_->act_io.probe(*impl_->actor_session);

        if (impl_->enc_io.in_shapes.empty() || impl_->enc_io.out_shapes.empty() ||
            impl_->act_io.in_shapes.size() < 2 || impl_->act_io.out_shapes.empty()) {
            std::cerr << "OnnxPolicy: invalid dual encoder/actor IO layout" << std::endl;
            return false;
        }

        obs_dim_ = static_cast<int>(shapeNumel(impl_->enc_io.in_shapes[0]));
        action_dim_ = static_cast<int>(shapeNumel(impl_->act_io.out_shapes[0]));
        impl_->obs_buf.assign(static_cast<size_t>(obs_dim_), 0.0f);
        impl_->latent_buf.assign(shapeNumel(impl_->enc_io.out_shapes[0]), 0.0f);

        // Encoder recurrent inputs: index 1..end
        const size_t enc_states = impl_->enc_io.in_shapes.size() - 1;
        impl_->enc_state_bufs.resize(enc_states);
        for (size_t i = 0; i < enc_states; ++i) {
            impl_->enc_state_bufs[i].assign(shapeNumel(impl_->enc_io.in_shapes[i + 1]), 0.0f);
        }

        // Actor inputs: [0]=obs, [1]=latent, [2..end]=recurrent states
        const size_t act_states = impl_->act_io.in_shapes.size() - 2;
        impl_->act_state_bufs.resize(act_states);
        for (size_t i = 0; i < act_states; ++i) {
            impl_->act_state_bufs[i].assign(shapeNumel(impl_->act_io.in_shapes[i + 2]), 0.0f);
        }

        impl_->loaded = true;

        // Zero-input startup dry-run self-check
        Eigen::VectorXf dummy_obs = Eigen::VectorXf::Zero(obs_dim_);
        Eigen::VectorXf dummy_act;
        if (!inference(dummy_obs, dummy_act)) {
            impl_->loaded = false;
            return false;
        }
        reset();
        std::cout << "OnnxPolicy: loaded dual encoder='" << encoder_path << "', actor='"
                  << actor_path << "' (obs=" << obs_dim_ << ", latent=" << impl_->latent_buf.size()
                  << ", act=" << action_dim_ << ")" << std::endl;
        return true;
    } catch (const std::exception& e) {
        std::cerr << "OnnxPolicy: failed to load dual policy: " << e.what() << std::endl;
        impl_->loaded = false;
        return false;
    }
}

void OnnxPolicy::reset() {
    impl_->resetStates();
}

bool OnnxPolicy::inference(const Eigen::VectorXf& observation, Eigen::VectorXf& action) {
    if (!impl_->loaded || !impl_->actor_session) {
        return false;
    }
    if (observation.size() != obs_dim_) {
        std::cerr << "OnnxPolicy: observation dim mismatch (got " << observation.size()
                  << ", expected " << obs_dim_ << ")" << std::endl;
        return false;
    }

    std::copy_n(observation.data(), obs_dim_, impl_->obs_buf.begin());

    try {
        if (impl_->dual_mode) {
            std::vector<Ort::Value> enc_inputs;
            enc_inputs.reserve(1 + impl_->enc_state_bufs.size());
            enc_inputs.push_back(impl_->makeTensor(impl_->obs_buf, impl_->enc_io.in_shapes[0]));
            for (size_t i = 0; i < impl_->enc_state_bufs.size(); ++i) {
                enc_inputs.push_back(
                    impl_->makeTensor(impl_->enc_state_bufs[i], impl_->enc_io.in_shapes[i + 1]));
            }

            auto enc_outputs = impl_->encoder_session->Run(
                Ort::RunOptions{nullptr},
                impl_->enc_io.in_names.data(), enc_inputs.data(), enc_inputs.size(),
                impl_->enc_io.out_names.data(), impl_->enc_io.out_names.size());

            const float* latent_ptr = enc_outputs[0].GetTensorData<float>();
            const size_t latent_n =
                enc_outputs[0].GetTensorTypeAndShapeInfo().GetElementCount();
            if (latent_n != impl_->latent_buf.size()) {
                impl_->latent_buf.resize(latent_n);
            }
            std::copy_n(latent_ptr, latent_n, impl_->latent_buf.begin());

            for (size_t i = 0; i < impl_->enc_state_bufs.size() && i + 1 < enc_outputs.size(); ++i) {
                const float* sp = enc_outputs[i + 1].GetTensorData<float>();
                const size_t sn = std::min(
                    impl_->enc_state_bufs[i].size(),
                    enc_outputs[i + 1].GetTensorTypeAndShapeInfo().GetElementCount());
                std::copy_n(sp, sn, impl_->enc_state_bufs[i].begin());
            }

            std::vector<Ort::Value> act_inputs;
            act_inputs.reserve(2 + impl_->act_state_bufs.size());
            act_inputs.push_back(impl_->makeTensor(impl_->obs_buf, impl_->act_io.in_shapes[0]));
            act_inputs.push_back(impl_->makeTensor(impl_->latent_buf, impl_->act_io.in_shapes[1]));
            for (size_t i = 0; i < impl_->act_state_bufs.size(); ++i) {
                act_inputs.push_back(
                    impl_->makeTensor(impl_->act_state_bufs[i], impl_->act_io.in_shapes[i + 2]));
            }

            auto act_outputs = impl_->actor_session->Run(
                Ort::RunOptions{nullptr},
                impl_->act_io.in_names.data(), act_inputs.data(), act_inputs.size(),
                impl_->act_io.out_names.data(), impl_->act_io.out_names.size());

            for (size_t i = 0; i < impl_->act_state_bufs.size() && i + 1 < act_outputs.size(); ++i) {
                const float* sp = act_outputs[i + 1].GetTensorData<float>();
                const size_t sn = std::min(
                    impl_->act_state_bufs[i].size(),
                    act_outputs[i + 1].GetTensorTypeAndShapeInfo().GetElementCount());
                std::copy_n(sp, sn, impl_->act_state_bufs[i].begin());
            }

            const float* ap = act_outputs[0].GetTensorData<float>();
            const size_t na = act_outputs[0].GetTensorTypeAndShapeInfo().GetElementCount();
            action.resize(static_cast<int>(na));
            std::copy_n(ap, na, action.data());
            return true;
        }

        // Single-session MLP or recurrent policy
        std::vector<Ort::Value> act_inputs;
        act_inputs.reserve(1 + impl_->act_state_bufs.size());
        act_inputs.push_back(impl_->makeTensor(impl_->obs_buf, impl_->act_io.in_shapes[0]));
        for (size_t i = 0; i < impl_->act_state_bufs.size(); ++i) {
            act_inputs.push_back(
                impl_->makeTensor(impl_->act_state_bufs[i], impl_->act_io.in_shapes[i + 1]));
        }

        auto act_outputs = impl_->actor_session->Run(
            Ort::RunOptions{nullptr},
            impl_->act_io.in_names.data(), act_inputs.data(), act_inputs.size(),
            impl_->act_io.out_names.data(), impl_->act_io.out_names.size());

        for (size_t i = 0; i < impl_->act_state_bufs.size() && i + 1 < act_outputs.size(); ++i) {
            const float* sp = act_outputs[i + 1].GetTensorData<float>();
            const size_t sn = std::min(
                impl_->act_state_bufs[i].size(),
                act_outputs[i + 1].GetTensorTypeAndShapeInfo().GetElementCount());
            std::copy_n(sp, sn, impl_->act_state_bufs[i].begin());
        }

        const float* ap = act_outputs[0].GetTensorData<float>();
        const size_t na = act_outputs[0].GetTensorTypeAndShapeInfo().GetElementCount();
        action.resize(static_cast<int>(na));
        std::copy_n(ap, na, action.data());
        return true;
    } catch (const std::exception& e) {
        std::cerr << "OnnxPolicy: inference failed: " << e.what() << std::endl;
        return false;
    }
}

#else

struct OnnxPolicy::Impl {};

OnnxPolicy::OnnxPolicy() : impl_(std::make_unique<Impl>()) {}
OnnxPolicy::~OnnxPolicy() = default;

bool OnnxPolicy::isAvailable() { return false; }

bool OnnxPolicy::load(const std::string& model_path) {
    std::cerr << "OnnxPolicy: ONNX Runtime was not found at CMake configure time; cannot load '"
              << model_path << "'" << std::endl;
    return false;
}

bool OnnxPolicy::loadDual(const std::string& encoder_path, const std::string& actor_path) {
    std::cerr << "OnnxPolicy: ONNX Runtime was not found at CMake configure time; cannot load '"
              << encoder_path << "' / '" << actor_path << "'" << std::endl;
    return false;
}

void OnnxPolicy::reset() {}

bool OnnxPolicy::inference(const Eigen::VectorXf& /*observation*/, Eigen::VectorXf& /*action*/) {
    return false;
}

#endif

} // namespace rl
} // namespace cerebellum
