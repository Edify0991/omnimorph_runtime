#ifndef OBSERVATION_BUILDER_H
#define OBSERVATION_BUILDER_H

#include <cstddef>
#include <functional>
#include <string>
#include <unordered_map>
#include <vector>
#include "cmd.h"
#include "rl_cfg.h"
#include "robot_state.h"

struct ObservationTermConfig
{
    std::string name;
    bool enabled = true;
    int count = 0;
    std::vector<std::string> components;
    std::string source;
    std::vector<std::string> target_order;
    std::string target_representation;
    std::string target_frame;
    std::vector<float> values;
};

struct ObservationFeatureContract
{
    std::vector<std::string> canonical_order;
    std::string representation;
    std::string frame;
};

struct ObservationFeatureContext
{
    std::unordered_map<std::string, std::vector<float>> named_features;
    std::unordered_map<std::string, ObservationFeatureContract> named_feature_contracts;
};

struct ObservationTermLayout
{
    std::string name;
    size_t offset = 0;
    size_t dim = 0;
};

class ObservationManifest
{
public:
    ObservationManifest() = default;
    explicit ObservationManifest(
        std::vector<ObservationTermConfig> terms,
        std::vector<ComputedFeatureCfg> computed_features = {})
        : terms_(std::move(terms)), computed_features_(std::move(computed_features)) {}
    static ObservationManifest loadFromYAML(const std::string &yaml_file);
    const std::vector<ObservationTermConfig> &terms() const;
    const std::vector<ComputedFeatureCfg> &computedFeatures() const;

private:
    std::vector<ObservationTermConfig> terms_;
    std::vector<ComputedFeatureCfg> computed_features_;
};

class ObservationBuilder
{
public:
    explicit ObservationBuilder(ObservationManifest manifest);

    // Hot-path zero-allocation overload reusing caller-owned buffer.
    void buildInto(
        const RobotState &robot,
        const Cmd &cmd,
        const std::vector<float> &last_action,
        double phase_t,
        const Sim2realCfg &cfg,
        const std::vector<int> &obs_index_map,
        const std::vector<int> &reference_index_map,
        const ObservationFeatureContext &feature_context,
        std::vector<float> *out_obs) const;

    std::vector<float> build(
        const RobotState &robot,
        const Cmd &cmd,
        const std::vector<float> &last_action,
        double phase_t,
        const Sim2realCfg &cfg,
        const std::vector<int> &obs_index_map,
        const std::vector<int> &reference_index_map = {},
        const ObservationFeatureContext &feature_context = {}) const;

    size_t expectedDim() const;
    const std::vector<std::string> &layoutDescription() const;
    std::vector<ObservationTermLayout> termLayout() const;

private:
    using GatherFn = std::function<void(
        const ObservationTermConfig &,
        const RobotState &,
        const Cmd &,
        const std::vector<float> &,
        double,
        const Sim2realCfg &,
        const std::vector<int> &,
        const std::vector<int> &,
        const ObservationFeatureContext &,
        std::vector<float> *)>;

    struct ObservationProvider
    {
        GatherFn gather;
        int default_dim = 0;
        bool supports_count = false;
        bool supports_components = false;
    };

    struct ResolvedObservationTerm
    {
        ObservationTermConfig config;
        GatherFn gather;
        size_t offset = 0;
        size_t dim = 0;
        std::string description;
    };

    static const std::unordered_map<std::string, ObservationProvider> &registry();
    static size_t resolveTermDim(const ObservationTermConfig &term, const ObservationProvider &provider);

    ObservationManifest manifest_;
    std::vector<ResolvedObservationTerm> resolved_terms_;
    std::vector<std::string> layout_description_;
    size_t expected_dim_ = 0;
};

#endif // OBSERVATION_BUILDER_H
