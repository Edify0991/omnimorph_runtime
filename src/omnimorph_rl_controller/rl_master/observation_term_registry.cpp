#include "rl_master/observation_term_registry.h"

#include <algorithm>
#include <stdexcept>

namespace rl_master
{

ObservationTermRegistry &ObservationTermRegistry::instance()
{
    static ObservationTermRegistry reg;
    return reg;
}

void ObservationTermRegistry::registerTerm(
    const std::string &term_name,
    ObservationTermDescriptor descriptor)
{
    if (term_name.empty() || !descriptor.gather)
    {
        throw std::invalid_argument("ObservationTermRegistry::registerTerm requires non-empty name and gather fn");
    }
    std::lock_guard<std::mutex> lock(mutex_);
    terms_[term_name] = std::move(descriptor);
}

bool ObservationTermRegistry::hasTerm(const std::string &term_name) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return terms_.find(term_name) != terms_.end();
}

std::optional<ObservationTermDescriptor> ObservationTermRegistry::findTerm(
    const std::string &term_name) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = terms_.find(term_name);
    if (it == terms_.end())
    {
        return std::nullopt;
    }
    return it->second;
}

std::vector<std::string> ObservationTermRegistry::registeredTermNames() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::string> names;
    names.reserve(terms_.size());
    for (const auto &kv : terms_)
    {
        names.push_back(kv.first);
    }
    std::sort(names.begin(), names.end());
    return names;
}

} // namespace rl_master
