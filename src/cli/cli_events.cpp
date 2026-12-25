#include "cli_events.h"

#include <iostream>

namespace insight {
namespace tools {

void print_event(const nlohmann::json& event) {
  std::cout << "ISAT_EVENT " << event.dump() << "\n";
  std::cout.flush();
}

nlohmann::json make_event(const std::string& type, bool ok, nlohmann::json data,
                          const std::string& error, const std::string& code) {
  nlohmann::json event = {{"type", type}, {"ok", ok}, {"data", std::move(data)}};
  if (!ok) {
    if (!error.empty())
      event["error"] = error;
    if (!code.empty())
      event["code"] = code;
  }
  return event;
}

void print_help(const std::string& text) {
  std::cout << text;
  if (text.empty() || text.back() != '\n')
    std::cout << "\n";
}

} // namespace tools
} // namespace insight
