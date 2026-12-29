#pragma once

#include "hakoniwa/sensor_adapter/force_torque_vibration.hpp"
#include "hakoniwa/sensor_adapter/ray_caster_provider.hpp"
#include "hakoniwa/sensor_adapter/sensor_adapter_implementation.hpp"
#include "hakoniwa/sensor_adapter/sensor_state.hpp"

#include <map>
#include <set>
#include <string>

namespace hakoniwa::robot_runtime::runtime::sensor {

/**
 * Sensor implementations linked into this application.
 *
 * The Runtime links no implementation itself. The application registers the
 * descriptor (hakoniwa-sensor-adapter SensorAdapterImplementation) of every
 * implementation library it links, before the manifest is resolved; the
 * registered names are the "linked" implementations of the catalog check.
 */
class SensorImplementationRegistry {
public:
    /**
     * Fails (returns false and sets error) on a null descriptor, an unsupported
     * descriptor version, an empty name, or a name registered twice.
     */
    [[nodiscard]] bool add(
        const ::hakoniwa::sensor_adapter::SensorAdapterImplementation* implementation,
        std::string* error = nullptr);
    [[nodiscard]] const ::hakoniwa::sensor_adapter::SensorAdapterImplementation* find(
        const std::string& name) const;
    [[nodiscard]] std::set<std::string> names() const;
    [[nodiscard]] bool add_state_provider(const ::hakoniwa::sensor_adapter::SensorStateProvider* provider);
    [[nodiscard]] const ::hakoniwa::sensor_adapter::SensorStateProvider* find_state_provider(
        const std::string& name) const;

    /**
     * Host-side models of an implementation (hakoniwa-sensor-adapter
     * HostModelImplementation, for example the force-torque vibration model).
     * Optional: an implementation without host models registers none. Fails on
     * a null descriptor, another descriptor version, an empty name, or a name
     * registered twice.
     */
    [[nodiscard]] bool add_host_models(
        const ::hakoniwa::sensor_adapter::HostModelImplementation* models,
        std::string* error = nullptr);
    [[nodiscard]] const ::hakoniwa::sensor_adapter::HostModelImplementation* find_host_models(
        const std::string& name) const;
    /**
     * The ray caster an implementation provides (hakoniwa-sensor-adapter
     * RayCasterProvider, RCP-*). Optional, at most one (RCP-210). Fails on a
     * null descriptor, another descriptor version, an empty name, a null
     * create_world, or a second provider.
     */
    [[nodiscard]] bool set_ray_caster_provider(
        const ::hakoniwa::sensor_adapter::RayCasterProvider* provider,
        std::string* error = nullptr);
    /** The registered provider, or nullptr: the world casts rays itself. */
    [[nodiscard]] const ::hakoniwa::sensor_adapter::RayCasterProvider* ray_caster_provider() const
    {
        return ray_caster_provider_;
    }
    void clear();

private:
    std::map<std::string, const ::hakoniwa::sensor_adapter::SensorAdapterImplementation*>
        implementations_;
    std::map<std::string, const ::hakoniwa::sensor_adapter::HostModelImplementation*>
        host_models_;
    const ::hakoniwa::sensor_adapter::RayCasterProvider* ray_caster_provider_ {nullptr};
    std::map<std::string, const ::hakoniwa::sensor_adapter::SensorStateProvider*> state_providers_;
};

/** The process-wide registry that the application fills at start-up. */
SensorImplementationRegistry& sensor_implementation_registry();

/** True when the descriptor provides the sensor type (catalog type names). */
[[nodiscard]] bool provides_sensor_type(
    const ::hakoniwa::sensor_adapter::SensorAdapterImplementation& implementation,
    const std::string& type);

} // namespace hakoniwa::robot_runtime::runtime::sensor
