#pragma once

#include "pipeline_strategy.h"

namespace insight::tools {
StrategyJson video_sequence(const PipelineImageGroup& group, int stride,
                            const std::filesystem::path& manifest);
StrategyJson video_pairs(const StrategyJson& sequence, const StrategyJson& retrieved);
void check_video_project(const StrategyJson& sequence, const StrategyJson& project);
} // namespace insight::tools
