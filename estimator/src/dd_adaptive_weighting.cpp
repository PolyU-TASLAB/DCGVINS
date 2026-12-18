#include "factor/dd_adaptive_weighting.h"
#include <algorithm>

namespace dd_weighting {

// 全局变量定义
WeightingStrategy CURRENT_WEIGHTING_STRATEGY = WeightingStrategy::FULL_ADAPTIVE;
bool ENABLE_WEIGHT_LOGGING = true;
std::string WEIGHT_LOG_PATH = "/tmp/dd_weight_log";

AdaptiveWeightParams g_weight_params;
AdaptiveWeightCalculator g_weight_calculator;

} // namespace dd_weighting
