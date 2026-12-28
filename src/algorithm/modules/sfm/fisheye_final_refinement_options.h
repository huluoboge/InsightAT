#pragma once

#include <string>
#include <vector>

namespace insight {
namespace sfm {

struct FisheyeFinalRefinementOptions {
  std::string reregistration = "off"; ///< off, record, on
  std::string high_precision = "off"; ///< off, on
  std::string criterion = "pnp";      ///< pnp, coincident, count
  double gain = 0.15;
  bool reverify = true;
  bool rebuild_tracks = true;
  bool supplement_ba = true;
  std::string schedule = "default"; ///< default, 4px, 2px
  int max_observations = 0;         ///< 0 uses the global BA setting.
  bool ba_only = false;
  std::string output_dir;
  std::string save_checkpoint;
  std::string resume_checkpoint;
  bool stop_after_checkpoint = false;
  bool auto_intrinsics = false; ///< Continue the default pipeline's intrinsic optimization.

  bool enabled() const {
    return reregistration != "off" || high_precision != "off" || ba_only ||
           !save_checkpoint.empty() || !resume_checkpoint.empty();
  }
};

struct FisheyeRefinementCliOption {
  const char* name;
  const char* default_value;
  const char* doc;
};

const std::vector<FisheyeRefinementCliOption>& fisheye_refinement_cli_options();
bool set_fisheye_refinement_option(FisheyeFinalRefinementOptions* options, const std::string& name,
                                   const std::string& value, std::string* error);

} // namespace sfm
} // namespace insight
