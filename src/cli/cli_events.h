#pragma once

#include <nlohmann/json.hpp>
#include <string>

namespace insight {
namespace tools {

constexpr int kExitOk = 0;
constexpr int kExitRun = 1;
constexpr int kExitUsage = 2;

/// Write one machine-readable line: `ISAT_EVENT ` plus compact JSON.
void print_event(const nlohmann::json& event);

/// Success or failure event with the shared `{type, ok, data}` shape.
nlohmann::json make_event(const std::string& type, bool ok,
                          nlohmann::json data = nlohmann::json::object(),
                          const std::string& error = "", const std::string& code = "");

/// Human help stays on stdout.
void print_help(const std::string& text);

} // namespace tools
} // namespace insight
