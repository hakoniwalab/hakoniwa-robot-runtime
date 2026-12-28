#include "embedded/type_registry.hpp"

#include <limits>
#include <utility>

namespace hakoniwa::robot_runtime::embedded::detail {
namespace {

struct StandardType {
    HakoRobotRuntimeDataType id;
    const char* name;
    size_t size;
};

constexpr StandardType standard_types[] = {
    {HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, "hakoniwa.robot_runtime.ActuatorCommand",
        sizeof(HakoRobotRuntimeActuatorCommandV1)},
    {HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1, "hakoniwa.robot_runtime.ActuatorState",
        sizeof(HakoRobotRuntimeActuatorStateV1)},
    {HAKO_ROBOT_RUNTIME_TYPE_BODY_STATE_V1, "hakoniwa.robot_runtime.BodyState",
        sizeof(HakoRobotRuntimeBodyStateV1)},
    {HAKO_ROBOT_RUNTIME_TYPE_JOINT_SENSOR_V1, "hakoniwa.robot_runtime.JointSensor",
        sizeof(HakoRobotRuntimeJointSensorV1)},
    {HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1, "hakoniwa.robot_runtime.Range",
        sizeof(HakoRobotRuntimeRangeV1)},
    {HAKO_ROBOT_RUNTIME_TYPE_IMU_V1, "hakoniwa.robot_runtime.Imu",
        sizeof(HakoRobotRuntimeImuV1)},
    {HAKO_ROBOT_RUNTIME_TYPE_FORCE_TORQUE_V1, "hakoniwa.robot_runtime.ForceTorque",
        sizeof(HakoRobotRuntimeForceTorqueV1)},
    {HAKO_ROBOT_RUNTIME_TYPE_MAGNETIC_FIELD_V1, "hakoniwa.robot_runtime.MagneticField",
        sizeof(HakoRobotRuntimeMagneticFieldV1)},
    {HAKO_ROBOT_RUNTIME_TYPE_PRESSURE_V1, "hakoniwa.robot_runtime.Pressure",
        sizeof(HakoRobotRuntimePressureV1)},
    {HAKO_ROBOT_RUNTIME_TYPE_GPS_V1, "hakoniwa.robot_runtime.Gps",
        sizeof(HakoRobotRuntimeGpsV1)},
    {HAKO_ROBOT_RUNTIME_TYPE_LIDAR_V1, "hakoniwa.robot_runtime.Lidar",
        sizeof(HakoRobotRuntimeLidarV1)},
    {HAKO_ROBOT_RUNTIME_TYPE_DEPTH_IMAGE_V1, "hakoniwa.robot_runtime.DepthImage",
        sizeof(HakoRobotRuntimeDepthImageV1)},
    {HAKO_ROBOT_RUNTIME_TYPE_RGB_IMAGES_V1, "hakoniwa.robot_runtime.RgbImages",
        sizeof(HakoRobotRuntimeRgbImagesV1)},
    {HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1, "hakoniwa.robot_runtime.Touch",
        sizeof(HakoRobotRuntimeTouchV1)},
};

} // namespace

HakoRobotRuntimeDataTypeInfoV1 DataTypeDefinition::describe() const noexcept
{
    return {name.c_str(), version, layout, byte_size};
}

DataTypeRegistry::DataTypeRegistry()
{
    for (const auto& type : standard_types) {
        types_.emplace(type.id, DataTypeDefinition {
            type.id, type.name, 1U, HAKO_ROBOT_RUNTIME_DATA_FIXED, type.size,
        });
    }
}

const DataTypeDefinition* DataTypeRegistry::find(HakoRobotRuntimeDataType id) const
{
    const std::lock_guard lock(mutex_);
    const auto it = types_.find(id);
    return it == types_.end() ? nullptr : &it->second;
}

const DataTypeDefinition* DataTypeRegistry::find_locked(
    std::string_view name, uint32_t version) const
{
    for (const auto& [id, type] : types_) {
        if (type.name == name && type.version == version) {
            return &type;
        }
    }
    return nullptr;
}

const DataTypeDefinition* DataTypeRegistry::find(std::string_view name, uint32_t version) const
{
    const std::lock_guard lock(mutex_);
    return find_locked(name, version);
}

int32_t DataTypeRegistry::add(
    const HakoRobotRuntimeDataTypeInfoV1& info, HakoRobotRuntimeDataType& id)
{
    if (info.name == nullptr || info.name[0] == '\0' || info.version == 0
        || info.byte_size == 0
        || (info.layout != HAKO_ROBOT_RUNTIME_DATA_FIXED
            && info.layout != HAKO_ROBOT_RUNTIME_DATA_VARIABLE)) {
        return HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT;
    }
    const std::lock_guard lock(mutex_);
    if (const auto* existing = find_locked(info.name, info.version)) {
        if (existing->layout != info.layout || existing->byte_size != info.byte_size) {
            return HAKO_ROBOT_RUNTIME_TYPE_MISMATCH;
        }
        id = existing->id;
        return HAKO_ROBOT_RUNTIME_OK;
    }
    if (std::string_view(info.name).starts_with("hakoniwa.robot_runtime.")) {
        return HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT;
    }
    if (next_custom_id_ == 0) {
        return HAKO_ROBOT_RUNTIME_ERROR;
    }
    const auto new_id = next_custom_id_;
    types_.emplace(new_id, DataTypeDefinition {
        new_id, info.name, info.version, info.layout, info.byte_size,
    });
    next_custom_id_ = new_id == std::numeric_limits<HakoRobotRuntimeDataType>::max()
        ? 0 : new_id + 1;
    id = new_id;
    return HAKO_ROBOT_RUNTIME_OK;
}

DataTypeRegistry& data_type_registry()
{
    static DataTypeRegistry registry;
    return registry;
}

} // namespace hakoniwa::robot_runtime::embedded::detail
