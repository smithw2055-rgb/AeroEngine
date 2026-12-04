#pragma once

#include "aero_engine/ecs/ComponentRegistry.hpp"

#include <string>
#include <string_view>

namespace aero_engine::bridge {

// Single-source-of-truth ComponentSchema JSON manifest generated directly from
// the zero-RTTI compile-time ComponentRegistry (includes byteOffset for Shared-Memory O(1) patching).
[[nodiscard]] inline std::string_view BuiltInComponentSchemasJson() noexcept {
    static const std::string cached = aero_engine::ecs::ComponentRegistry::Global().ExportSchemasJson();
    return cached;
}

} // namespace aero_engine::bridge
