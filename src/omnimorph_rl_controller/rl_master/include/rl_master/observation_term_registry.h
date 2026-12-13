#ifndef RL_MASTER_OBSERVATION_TERM_REGISTRY_H
#define RL_MASTER_OBSERVATION_TERM_REGISTRY_H

#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "rl_master/observation_builder.h"

namespace rl_master
{

using ObservationTermGatherFn = std::function<void(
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

using ObservationTermValidateFn = std::function<void(const ObservationTermConfig &)>;

struct ObservationTermDescriptor
{
    ObservationTermGatherFn gather;
    ObservationTermValidateFn validate;
    int default_dim = 0;
    bool supports_count = true;
    bool supports_components = false;
};

// Dynamic plugin registry allowing external robot/paper packages to register custom
// observation terms without modifying observation_builder.cpp.
class ObservationTermRegistry
{
public:
    static ObservationTermRegistry &instance();

    void registerTerm(const std::string &term_name, ObservationTermDescriptor descriptor);
    bool hasTerm(const std::string &term_name) const;
    std::optional<ObservationTermDescriptor> findTerm(const std::string &term_name) const;
    std::vector<std::string> registeredTermNames() const;

private:
    ObservationTermRegistry() = default;

    mutable std::mutex mutex_;
    std::unordered_map<std::string, ObservationTermDescriptor> terms_;
};

struct ObservationTermRegistrar
{
    ObservationTermRegistrar(const std::string &term_name, ObservationTermDescriptor descriptor)
    {
        ObservationTermRegistry::instance().registerTerm(term_name, std::move(descriptor));
    }
};

} // namespace rl_master

#define OMNIMORPH_OBS_CONCAT_IMPL(a, b) a##b
#define OMNIMORPH_OBS_CONCAT(a, b) OMNIMORPH_OBS_CONCAT_IMPL(a, b)
#define OMNIMORPH_REGISTER_OBS_TERM(term_name_str, descriptor_expr) \
    static ::rl_master::ObservationTermRegistrar OMNIMORPH_OBS_CONCAT(_omnimorph_obs_reg_, __LINE__)( \
        (term_name_str), (descriptor_expr))

#endif // RL_MASTER_OBSERVATION_TERM_REGISTRY_H
