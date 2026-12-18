#include <cstdlib>
#ifndef DD_ADAPTIVE_WEIGHTING_H_
#define DD_ADAPTIVE_WEIGHTING_H_

#include <cmath>
#include <algorithm>
#include <vector>
#include <mutex>
#include <fstream>
#include <iomanip>
#include <Eigen/Core>
#include <ros/ros.h>
#include <sys/stat.h> // for mkdir

#include "gnss_dd_quality.hpp"

namespace dd_weighting {

// ============================================================================
// 加权策略枚举
// ============================================================================
enum class WeightingStrategy {
    FIXED_WEIGHT = 0,
    SNR_ONLY = 1,
    ELEVATION_ONLY = 2,
    FULL_ADAPTIVE = 3
};

inline const char* getStrategyName(WeightingStrategy strategy) {
    switch (strategy) {
        case WeightingStrategy::FIXED_WEIGHT: return "fixed";
        case WeightingStrategy::SNR_ONLY: return "snr";
        case WeightingStrategy::ELEVATION_ONLY: return "elev";
        case WeightingStrategy::FULL_ADAPTIVE: return "full";
        default: return "unknown";
    }
}

// ============================================================================
// 全局配置
// ============================================================================
extern WeightingStrategy CURRENT_WEIGHTING_STRATEGY;
extern bool ENABLE_WEIGHT_LOGGING;
extern std::string WEIGHT_LOG_PATH;

// ============================================================================
// 加权参数
// ============================================================================
struct AdaptiveWeightParams {
    double snr_min = 20.0;
    double snr_max = 50.0;
    double elev_min_deg = 5.0;
    double elev_max_deg = 90.0;
    double timeout_degraded = 0.5;
    double timeout_disconnect = 2.0;
    double decay_rate = 0.9;
    double base_measurement_std = 20.0;
};
extern AdaptiveWeightParams g_weight_params;

// ============================================================================
// 权重记录结构
// ============================================================================
struct WeightRecord {
    double timestamp;
    int sat1_id, sat2_id;
    double snr1, snr2;
    double elev1_deg, elev2_deg;
    double comm_delay;
    double w_snr, w_elev, w_time;
    double final_weight;
    double observed_dd, predicted_dd, residual;
    WeightingStrategy strategy;
    // True when both satellite SNR inputs were formed from all four DD C/N0 values.
    bool four_cn0_available = false;
};

// ============================================================================
// 核心权重计算类
// ============================================================================
class AdaptiveWeightCalculator {
public:
    AdaptiveWeightCalculator() : strategy_(WeightingStrategy::FULL_ADAPTIVE) {}
    
    void setStrategy(WeightingStrategy strategy) { strategy_ = strategy; }
    
    double computeWeight(double snr1, double snr2, double elev1_rad, double elev2_rad,
                        double comm_delay, double quality_weight = 1.0, double measurement_std = 20.0) {
        double final_weight = 0.0;
        last_w_snr_ = 1.0; last_w_elev_ = 1.0; last_w_time_ = 1.0;
        
        switch (strategy_) {
            case WeightingStrategy::FIXED_WEIGHT:
                final_weight = quality_weight;
                break;
            case WeightingStrategy::SNR_ONLY:
                last_w_snr_ = computeSNRWeight(snr1, snr2);
                final_weight = quality_weight * last_w_snr_;
                break;
            case WeightingStrategy::ELEVATION_ONLY:
                last_w_elev_ = computeElevationWeight(elev1_rad, elev2_rad);
                final_weight = quality_weight * last_w_elev_;
                break;
            case WeightingStrategy::FULL_ADAPTIVE:
            default:
                last_w_snr_ = computeSNRWeight(snr1, snr2);
                last_w_elev_ = computeElevationWeight(elev1_rad, elev2_rad);
                last_w_time_ = computeTimeDecayWeight(comm_delay);
                
                // DCGVINS_RATIONAL_WEIGHT_V1
                {
                    static const double gain = []() {
                        ROS_INFO(
                            "DCGVINS_RATIONAL_WEIGHT gain=%.6f",
                            4.0);
                        return 4.0;
                    }();

                    const double q =
                        last_w_snr_ * last_w_elev_;

                    if (gain == 1.0)
                    {
                        // Preserve the original formula.
                        final_weight =
                            quality_weight *
                            last_w_snr_ *
                            last_w_elev_ *
                            last_w_time_;
                    }
                    else
                    {
                        const double mapped_quality =
                            gain * q /
                            (1.0 + (gain - 1.0) * q);

                        final_weight =
                            quality_weight *
                            mapped_quality *
                            last_w_time_;
                    }
                }

                break;
        }
        return std::max(0.01, std::min(final_weight, 1.0));
    }
    
    void getLastComponentWeights(double& w_snr, double& w_elev, double& w_time) const {
        w_snr = last_w_snr_; w_elev = last_w_elev_; w_time = last_w_time_;
    }
    
    double computeSNRWeight(double snr1, double snr2) const {
        const auto& p = g_weight_params;
        double s1 = std::max(p.snr_min, std::min(snr1, p.snr_max));
        double s2 = std::max(p.snr_min, std::min(snr2, p.snr_max));
        double rng = p.snr_max - p.snr_min;
        if (rng < 1e-6) return 0.5;
        return std::max(std::min((s1-p.snr_min)/rng, (s2-p.snr_min)/rng), 0.1);
    }
    
    double computeElevationWeight(double e1, double e2) const {
        const auto& p = g_weight_params;
        double min_rad = p.elev_min_deg * M_PI / 180.0;
        double max_rad = p.elev_max_deg * M_PI / 180.0;
        double s1 = std::pow(std::sin(std::max(min_rad, std::min(e1, max_rad))), 2);
        double s2 = std::pow(std::sin(std::max(min_rad, std::min(e2, max_rad))), 2);
        double sum = s1 + s2;
        return (sum < 1e-10) ? 0.01 : std::max((2.0 * s1 * s2) / sum, 0.01);
    }
    
    double computeTimeDecayWeight(double delay) const {
        const auto& p = g_weight_params;
        if (delay < p.timeout_degraded) return 1.0;
        if (delay >= p.timeout_disconnect) return 0.0;
        double periods = (delay - p.timeout_degraded) / p.timeout_degraded;
        return std::max(0.1, std::pow(p.decay_rate, periods));
    }
    
private:
    WeightingStrategy strategy_;
    mutable double last_w_snr_ = 1.0, last_w_elev_ = 1.0, last_w_time_ = 1.0;
};
extern AdaptiveWeightCalculator g_weight_calculator;

// ============================================================================
// 权重日志记录器
// ============================================================================
class WeightLogger {
public:
    static WeightLogger& getInstance() {
        static WeightLogger instance;
        return instance;
    }
    
    // 初始化日志文件
    void initialize(const std::string& output_path, WeightingStrategy strategy) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (file_.is_open()) file_.close();
        
        // 确保目录存在
        std::string cmd = "mkdir -p " + output_path;
        system(cmd.c_str());
        
        std::string filename = output_path + "/dd_weight_log_" + 
                               getStrategyName(strategy) + ".csv"; // Fixed naming
                               
        // 这里特别改成覆盖模式 (out)，而不是追加 (app)，防止数据重复
        file_.open(filename, std::ios::out);
        
        if (file_.is_open()) {
            file_ << "timestamp,sat1_id,sat2_id,snr1,snr2,elev1_deg,elev2_deg,"
                  << "comm_delay,w_snr,w_elev,w_time,final_weight,"
                  << "psr_dd_obs,predicted_dd,residual,strategy,cn0_mode\n";
            initialized_ = true;
            ROS_INFO("[WeightLogger] SUCCESS: Log file created at %s", filename.c_str());
        } else {
            ROS_ERROR("[WeightLogger] FAILED to open file: %s", filename.c_str());
        }
    }
    
    void log(const WeightRecord& r) {
        if (!initialized_ || !ENABLE_WEIGHT_LOGGING) return;
        std::lock_guard<std::mutex> lock(mutex_);
        file_ << std::fixed << std::setprecision(6) << r.timestamp << ","
              << r.sat1_id << "," << r.sat2_id << ","
              << std::setprecision(2) << r.snr1 << "," << r.snr2 << ","
              << r.elev1_deg << "," << r.elev2_deg << ","
              << std::setprecision(4) << r.comm_delay << ","
              << std::setprecision(6) << r.w_snr << "," << r.w_elev << "," 
              << r.w_time << "," << r.final_weight << ","
              << std::setprecision(3) << r.observed_dd << "," 
              << r.predicted_dd << "," << r.residual << ","
              << static_cast<int>(r.strategy) << ","
              << ((r.strategy == WeightingStrategy::SNR_ONLY ||
                   r.strategy == WeightingStrategy::FULL_ADAPTIVE)
                      ? (r.four_cn0_available ? "FOUR_CN0" : "LEGACY_FALLBACK")
                      : "NOT_USED")
              << "\n";
    }
    
    void close() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (file_.is_open()) file_.close();
    }

private:
    WeightLogger() = default;
    ~WeightLogger() { close(); }
    std::ofstream file_;
    std::mutex mutex_;
    bool initialized_ = false;
};

// ============================================================================
// 辅助函数：参数加载 + 自动初始化 (核心修复)
// ============================================================================
inline void loadWeightingParamsFromROS() {
    // 1. 加载策略
    

    CURRENT_WEIGHTING_STRATEGY =
        WeightingStrategy::FULL_ADAPTIVE;
    g_weight_calculator.setStrategy(CURRENT_WEIGHTING_STRATEGY);
    
    // 2. 加载参数
    ros::param::get("snr_min", g_weight_params.snr_min);
    ros::param::get("snr_max", g_weight_params.snr_max);
    
    // 3. 关键：获取输出路径并初始化
    bool enable_log = true;
    ros::param::get("enable_weight_logging", enable_log);
    ENABLE_WEIGHT_LOGGING = enable_log;

    std::string output_path;
    // 优先读取全局路径 (Shell脚本设置的路径)
    if (!ros::param::get("/output_dir", output_path)) {
        // 其次读取私有路径
        if (!ros::param::get("~output_dir", output_path)) {
             output_path = "/root/catkin_ws/src/GVINS/output_realtime";
        }
    }

    // 立即初始化 Logger
    if (ENABLE_WEIGHT_LOGGING) {
        WeightLogger::getInstance().initialize(output_path, CURRENT_WEIGHTING_STRATEGY);
    }

    ROS_INFO("[DD Weighting] Loaded Strategy: %s", getStrategyName(CURRENT_WEIGHTING_STRATEGY));
    ROS_INFO("[DD Weighting] Log Path: %s", output_path.c_str());
}

#define DD_COMPUTE_ADAPTIVE_WEIGHT(s1, s2, e1, e2, d, q, std) \
    dd_weighting::g_weight_calculator.computeWeight(s1, s2, e1, e2, d, q, std)

#define DD_LOG_WEIGHT(record) \
    dd_weighting::WeightLogger::getInstance().log(record)

} // namespace dd_weighting

#endif // DD_ADAPTIVE_WEIGHTING_H_