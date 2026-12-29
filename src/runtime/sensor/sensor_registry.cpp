#include "runtime/sensor/sensor_registry.hpp"

#include <algorithm>

namespace hakoniwa::robot_runtime::runtime::sensor {

namespace sa = ::hakoniwa::sensor_adapter;

bool SensorImplementationRegistry::add(
    const sa::SensorAdapterImplementation* implementation,
    std::string* error)
{
    const auto fail = [error](std::string message) {
        if (error != nullptr) {
            *error = std::move(message);
        }
        return false;
    };
    if (implementation == nullptr) {
        return fail("sensor implementation descriptor is null");
    }
    if (!sa::supports_implementation_version(implementation->version)) {
        return fail("sensor implementation descriptor has version "
            + std::to_string(implementation->version) + ", supported versions: 1 to "
            + std::to_string(sa::kSensorAdapterImplementationVersion));
    }
    if (implementation->name == nullptr || implementation->name[0] == '\0') {
        return fail("sensor implementation descriptor has no name");
    }
    if (!implementations_.emplace(implementation->name, implementation).second) {
        return fail(std::string("sensor implementation registered twice: ") + implementation->name);
    }
    return true;
}

const sa::SensorAdapterImplementation* SensorImplementationRegistry::find(
    const std::string& name) const
{
    const auto found = implementations_.find(name);
    return found == implementations_.end() ? nullptr : found->second;
}

std::set<std::string> SensorImplementationRegistry::names() const
{
    std::set<std::string> result;
    for (const auto& [name, implementation] : implementations_) {
        result.insert(name);
    }
    return result;
}

bool SensorImplementationRegistry::add_state_provider(const sa::SensorStateProvider* provider)
{
    if (!provider || provider->version != sa::kSensorStateProviderVersion
        || !provider->name || !provider->name[0] || !provider->find) {
        return false;
    }
    const auto [entry, inserted] = state_providers_.emplace(provider->name, provider);
    return inserted || entry->second == provider;
}

const sa::SensorStateProvider* SensorImplementationRegistry::find_state_provider(
    const std::string& name) const
{
    const auto found = state_providers_.find(name);
    return found == state_providers_.end() ? nullptr : found->second;
}

bool SensorImplementationRegistry::add_host_models(
    const sa::HostModelImplementation* models,
    std::string* error)
{
    const auto fail = [error](std::string message) {
        if (error != nullptr) {
            *error = std::move(message);
        }
        return false;
    };
    if (models == nullptr) {
        return fail("host model descriptor is null");
    }
    if (models->version != sa::kHostModelImplementationVersion) {
        return fail("host model descriptor has version " + std::to_string(models->version)
            + ", expected " + std::to_string(sa::kHostModelImplementationVersion));
    }
    if (models->name == nullptr || models->name[0] == '\0') {
        return fail("host model descriptor has no name");
    }
    if (!host_models_.emplace(models->name, models).second) {
        return fail(std::string("host models registered twice: ") + models->name);
    }
    return true;
}

const sa::HostModelImplementation* SensorImplementationRegistry::find_host_models(
    const std::string& name) const
{
    const auto found = host_models_.find(name);
    return found == host_models_.end() ? nullptr : found->second;
}

bool SensorImplementationRegistry::set_ray_caster_provider(
    const sa::RayCasterProvider* provider,
    std::string* error)
{
    const auto fail = [error](std::string message) {
        if (error != nullptr) {
            *error = std::move(message);
        }
        return false;
    };
    if (provider == nullptr) {
        return fail("ray caster provider descriptor is null");
    }
    if (provider->version != sa::kRayCasterProviderVersion) {
        return fail("ray caster provider descriptor has version " + std::to_string(provider->version)
            + ", expected " + std::to_string(sa::kRayCasterProviderVersion));
    }
    if (provider->name == nullptr || provider->name[0] == '\0') {
        return fail("ray caster provider descriptor has no name");
    }
    if (provider->create_world == nullptr) {
        return fail(std::string("ray caster provider ") + provider->name + " has no create_world");
    }
    if (ray_caster_provider_ != nullptr) {
        return fail(std::string("a second ray caster provider: ") + provider->name
            + " (already " + ray_caster_provider_->name + ")");
    }
    ray_caster_provider_ = provider;
    return true;
}

void SensorImplementationRegistry::clear()
{
    implementations_.clear();
    host_models_.clear();
    ray_caster_provider_ = nullptr;
    state_providers_.clear();
}

SensorImplementationRegistry& sensor_implementation_registry()
{
    static SensorImplementationRegistry registry;
    return registry;
}

bool provides_sensor_type(const sa::SensorAdapterImplementation& implementation, const std::string& type)
{
    const auto types = sa::provided_sensor_types(implementation);
    return std::find(types.begin(), types.end(), type) != types.end();
}

} // namespace hakoniwa::robot_runtime::runtime::sensor
