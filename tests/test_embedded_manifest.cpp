#include "factory/manifest_factory_internal.hpp"

#include <iostream>

int main(int argc, char* argv[])
{
    using namespace hakoniwa::robot_runtime;
    if (argc != 2) {
        return 1;
    }
    factory::detail::ResolvedManifest manifest;
    std::string error;
    if (factory::detail::resolve_manifest(argv[1], manifest, &error)
        || error.find("pdu_def") == std::string::npos) {
        std::cerr << "Endpoint mode must require pdu_def: " << error << '\n';
        return 1;
    }
    if (!factory::detail::resolve_manifest(
            argv[1], manifest, &error, runtime::RuntimeInputMode::Embedded)
        || !manifest.pdu_definition_path.empty() || !manifest.endpoint_path.empty()
        || manifest.runtime_input.mode != runtime::RuntimeInputMode::Embedded) {
        std::cerr << "Embedded manifest resolution failed: " << error << '\n';
        return 1;
    }
    return 0;
}
