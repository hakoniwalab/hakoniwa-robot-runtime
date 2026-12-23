#pragma once

#include "hakoniwa/robot_runtime/embedded/io_extension.h"

#include <map>
#include <mutex>
#include <string>
#include <string_view>

namespace hakoniwa::robot_runtime::embedded::detail {

struct DataTypeDefinition {
    HakoRobotRuntimeDataType id;
    std::string name;
    uint32_t version;
    HakoRobotRuntimeDataLayout layout;
    size_t byte_size;

    [[nodiscard]] HakoRobotRuntimeDataTypeInfoV1 describe() const noexcept;
};

/** Registered definitions are immutable and their addresses never change. */
class DataTypeRegistry {
public:
    DataTypeRegistry();

    [[nodiscard]] const DataTypeDefinition* find(HakoRobotRuntimeDataType id) const;
    [[nodiscard]] const DataTypeDefinition* find(std::string_view name, uint32_t version) const;
    int32_t add(const HakoRobotRuntimeDataTypeInfoV1& info, HakoRobotRuntimeDataType& id);

private:
    [[nodiscard]] const DataTypeDefinition* find_locked(
        std::string_view name, uint32_t version) const;

    mutable std::mutex mutex_;
    std::map<HakoRobotRuntimeDataType, DataTypeDefinition> types_;
    HakoRobotRuntimeDataType next_custom_id_ {0x80000000U};
};

DataTypeRegistry& data_type_registry();

} // namespace hakoniwa::robot_runtime::embedded::detail
