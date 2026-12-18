#include "real_time_dd_processor.hpp"
#include <limits>
#include <algorithm>
#include <cmath>
#include <set>
#include <mutex>

RealTimeDDProcessor::RealTimeDDProcessor(double time_sync_threshold)
    : time_sync_threshold_(time_sync_threshold), 
      max_time_diff_(time_sync_threshold),
      total_dd_generated_(0), 
      last_cleanup_time_(0.0)
{
    ROS_INFO("Real-time DD processor initialized with sync threshold: %.3f s", time_sync_threshold);
}

void RealTimeDDProcessor::initializeAgent(int agent_id) 
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (agent_ephem_managers_.count(agent_id) == 0) {
        agent_ephem_managers_[agent_id] = 
            std::make_shared<EphemerisManager>(agent_id);
        ROS_INFO("Initialized ephemeris manager for agent %d", agent_id);
    }
}

void RealTimeDDProcessor::addEphemeris(int agent_id, const EphemBasePtr& ephem) 
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (agent_ephem_managers_.count(agent_id) == 0) {
        // 在锁内初始化，但不重复获取锁
        if (agent_ephem_managers_.count(agent_id) == 0) {
            agent_ephem_managers_[agent_id] = 
                std::make_shared<EphemerisManager>(agent_id);
            ROS_INFO("Initialized ephemeris manager for agent %d", agent_id);
        }
    }
    agent_ephem_managers_[agent_id]->addEphemeris(ephem);
    
    ROS_DEBUG_THROTTLE(5.0, "Agent %d: Added ephemeris for sat %d", 
                       agent_id, ephem->sat);
}

// 🔧 核心修复：完全重写processRealtimeObservations函数
void RealTimeDDProcessor::processRealtimeObservations(
    int agent_id,
    const std::vector<ObsPtr>& observations,
    const std::vector<EphemBasePtr>& ephemeris,
    double timestamp,
    double arrival_time)
{
    ROS_DEBUG("Processing realtime observations for agent %d at time %.6f", 
              agent_id, timestamp);
    
    // 🔧 第一步：加锁，添加数据到缓冲区
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        
        // ============================================================
        // R1 communication-impairment fix:
        // Match observations by GNSS measurement epoch, NOT arrival order.
        //
        // Rules:
        // 1) A slot that already contains this agent cannot be reused.
        //    This prevents A(t+1) from overwriting A(t).
        // 2) Among all eligible slots within time_sync_threshold_,
        //    choose the slot with the nearest measurement timestamp.
        // ============================================================
        TimeAlignedObs* aligned_obs = nullptr;
        double best_time_diff = time_sync_threshold_ + 1.0;

        for (auto& obs_slot : time_aligned_buffer_) {

            // Same-agent exclusion:
            // one measurement from each agent at most in one slot.
            if (obs_slot.agent_observations.count(agent_id) > 0) {
                continue;
            }

            // IMPORTANT:
            // timestamp is GNSS measurement time, not callback arrival time.
            const double dt =
                std::abs(obs_slot.timestamp - timestamp);

            // Nearest measurement-epoch matching.
            if (dt <= time_sync_threshold_ &&
                dt < best_time_diff)
            {
                best_time_diff = dt;
                aligned_obs = &obs_slot;
            }
        }

        // No compatible slot exists:
        // create a new slot anchored at this measurement epoch.
        if (!aligned_obs) {
            TimeAlignedObs new_slot;
            new_slot.timestamp = timestamp;

            time_aligned_buffer_.push_back(new_slot);
            aligned_obs = &time_aligned_buffer_.back();

            best_time_diff = 0.0;

            ROS_DEBUG(
                "Created new DD slot: agent=%d, meas_time=%.6f",
                agent_id,
                timestamp);
        }
        else {
            ROS_DEBUG(
                "Matched agent %d meas_time=%.6f to slot_time=%.6f "
                "(pair candidate dt=%.6f s)",
                agent_id,
                timestamp,
                aligned_obs->timestamp,
                best_time_diff);
        }

        // Store the observation.
        aligned_obs->agent_observations[agent_id] = observations;
        aligned_obs->agent_ephemeris[agent_id] = ephemeris;

        // Keep measurement time and communication-arrival time separate.
        aligned_obs->agent_measurement_times[agent_id] = timestamp;
        aligned_obs->agent_arrival_times[agent_id] = arrival_time;

        ROS_DEBUG(
            "Added agent %d to slot %.6f "
            "(measurement_time=%.6f, arrival_time=%.6f, total_agents=%zu)",
            agent_id,
            aligned_obs->timestamp,
            timestamp,
            arrival_time,
            aligned_obs->agent_observations.size());
    }
    
    // 🔧 第二步：查找并移除可处理的槽（加锁-复制-移除-解锁）
    TimeAlignedObs slot_to_process;
    bool found_ready_slot = false;
    
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        
        // 查找第一个完整的槽（至少有2个agent的数据）
        auto slot_it = std::find_if(time_aligned_buffer_.begin(), 
                                   time_aligned_buffer_.end(),
                                   [](const TimeAlignedObs& obs) {
                                       return obs.agent_observations.size() >= 2;
                                   });
        
        if (slot_it != time_aligned_buffer_.end()) {
            // 复制槽数据
            slot_to_process = *slot_it;
            found_ready_slot = true;
            
            // 立即从缓冲区移除
            time_aligned_buffer_.erase(slot_it);
            
            ROS_DEBUG("Found complete slot at time %.6f, removed from buffer", 
                      slot_to_process.timestamp);
        }
        
        // 定期清理：移除过期的不完整槽
        double current_time = timestamp;  // 🔧 关键修复：使用GNSS时间戳而不是ROS系统时间
        auto old_size = time_aligned_buffer_.size();
        
        time_aligned_buffer_.erase(
            std::remove_if(time_aligned_buffer_.begin(),
                          time_aligned_buffer_.end(),
                          [current_time](const TimeAlignedObs& obs) {
                              // 移除超过5秒且不完整的槽
                              return (current_time - obs.timestamp) > 5.0 && 
                                     obs.agent_observations.size() < 2;
                          }),
            time_aligned_buffer_.end());
        
        if (time_aligned_buffer_.size() != old_size) {
            ROS_INFO("Cleaned up %zu incomplete/old slots from buffer", 
                     old_size - time_aligned_buffer_.size());
        }
    }
    
    // 🔧 第三步：在锁外处理复制出来的数据
    if (found_ready_slot) {
        try {
            computeDoubleDifferencesForSlot(slot_to_process);
            ROS_DEBUG("Successfully processed slot at time %.6f", slot_to_process.timestamp);
            
        } catch (const std::exception& e) {
            ROS_ERROR("DD computation for slot %.6f failed: %s", 
                      slot_to_process.timestamp, e.what());
        }
    }
    
    // 🔧 第四步：定期清理旧数据（降低频率，避免性能问题）
    static ros::Time last_cleanup = ros::Time::now();
    ros::Time current_ros_time = ros::Time::now();
    
    if ((current_ros_time - last_cleanup).toSec() > 10.0) {
        cleanupOldData(timestamp, 30.0);  // 🔧 修复：使用GNSS时间戳进行清理
        last_cleanup = current_ros_time;
        ROS_DEBUG("Performed periodic cleanup");
    }
}

void RealTimeDDProcessor::computeDoubleDifferencesForSlot(const TimeAlignedObs& slot)
{
    ROS_INFO("=== Starting DD computation for slot at time %.3f ===", slot.timestamp);
    
    // 如果只有一个agent的数据，直接返回
    if (slot.agent_observations.size() < 2) {
        ROS_WARN("Only %zu agents available, need 2, skipping DD", 
                 slot.agent_observations.size());
        return;
    }
    
    auto it = slot.agent_observations.begin();
    int agent1_id = it->first;
    const auto& obs1_list = it->second;
    
    ++it;
    int agent2_id = it->first;
    const auto& obs2_list = it->second;
    
    double network_delay = 0.0;
    double pair_dt = -1.0;

    auto a1_it = slot.agent_arrival_times.find(agent1_id);
    auto a2_it = slot.agent_arrival_times.find(agent2_id);
    auto m1_it = slot.agent_measurement_times.find(agent1_id);
    auto m2_it = slot.agent_measurement_times.find(agent2_id);

    if (a1_it != slot.agent_arrival_times.end() &&
        a2_it != slot.agent_arrival_times.end() &&
        m1_it != slot.agent_measurement_times.end() &&
        m2_it != slot.agent_measurement_times.end() &&
        a1_it->second > 0.0 &&
        a2_it->second > 0.0)
    {
        const double arrival_delta =
            a2_it->second - a1_it->second;

        const double measurement_delta =
            m2_it->second - m1_it->second;

        // Measurement-epoch synchronization quality.
        // This must remain small even when communication delay increases.
        pair_dt = std::abs(measurement_delta);

        // Relative inter-agent message-delivery delay.
        network_delay =
            std::abs(arrival_delta - measurement_delta);
    }

    ROS_INFO_THROTTLE(
        1.0,
        "R1 COMM: "
        "agent%d meas=%.6f arrival=%.6f, "
        "agent%d meas=%.6f arrival=%.6f, "
        "pair_dt=%.3f s, "
        "network_delay=%.3f s",
        agent1_id,
        m1_it != slot.agent_measurement_times.end() ? m1_it->second : 0.0,
        a1_it != slot.agent_arrival_times.end() ? a1_it->second : 0.0,
        agent2_id,
        m2_it != slot.agent_measurement_times.end() ? m2_it->second : 0.0,
        a2_it != slot.agent_arrival_times.end() ? a2_it->second : 0.0,
        pair_dt,
        network_delay);

    ROS_INFO("Computing DD: Agent %d has %zu obs, Agent %d has %zu obs", 
             agent1_id, obs1_list.size(), agent2_id, obs2_list.size());
    
    // 找共同卫星
    std::set<int> sats1, sats2, common_sats;
    for (const auto& obs : obs1_list) {
        if (obs && obs->sat > 0) sats1.insert(obs->sat);
    }
    for (const auto& obs : obs2_list) {
        if (obs && obs->sat > 0) sats2.insert(obs->sat);
    }
    
    ROS_INFO("Agent %d sats: %zu, Agent %d sats: %zu", 
             agent1_id, sats1.size(), agent2_id, sats2.size());
    
    std::set_intersection(sats1.begin(), sats1.end(),
                         sats2.begin(), sats2.end(),
                         std::inserter(common_sats, common_sats.begin()));
    
    ROS_INFO("Found %zu common satellites", common_sats.size());
    
    // 打印共同卫星列表
    if (!common_sats.empty()) {
        std::stringstream ss;
        for (int sat : common_sats) ss << sat << " ";
        ROS_INFO("Common satellites: %s", ss.str().c_str());
    }
    
    // 检查最小要求
    if (common_sats.size() < 2) {
        ROS_WARN("Insufficient common sats (%zu < 2), skipping DD", 
                common_sats.size());
        return;
    }
    
    // 🔧 关键修复：星历检查使用锁保护
    std::set<int> sats_with_valid_ephem;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        
        // 确保星历管理器已初始化
        if (agent_ephem_managers_.count(agent1_id) == 0) {
            ROS_INFO("Creating ephemeris manager for agent %d", agent1_id);
            agent_ephem_managers_[agent1_id] = 
                std::make_shared<EphemerisManager>(agent1_id);
        }
        if (agent_ephem_managers_.count(agent2_id) == 0) {
            ROS_INFO("Creating ephemeris manager for agent %d", agent2_id);
            agent_ephem_managers_[agent2_id] = 
                std::make_shared<EphemerisManager>(agent2_id);
        }
        
        // 检查星历可用性
        ROS_INFO("Checking ephemeris availability...");
        for (int sat_id : common_sats) {
            auto ephem = agent_ephem_managers_[agent1_id]->getBestEphemeris(
                sat_id, slot.timestamp);
            if (ephem) {
                sats_with_valid_ephem.insert(sat_id);
            }
        }
    }
    
    ROS_INFO("After ephemeris check: %zu satellites have valid ephemeris", 
             sats_with_valid_ephem.size());
    
    if (sats_with_valid_ephem.size() < 2) {
        ROS_WARN("Insufficient satellites with ephemeris (%zu < 2), skipping DD", 
                sats_with_valid_ephem.size());
        return;
    }
    
    // Group common satellites by GNSS constellation.
    // DD factors are formed only within the same constellation so that
    // inter-system receiver biases are not mixed into a DD measurement.
    std::map<uint32_t, std::set<int>> sats_by_system;

    for (int sat_id : sats_with_valid_ephem) {
        const uint32_t sys = satsys(sat_id, NULL);

        // Cooperative DD uses only constellations whose primary-band
        // pseudorange observations do not require GLONASS FDMA
        // inter-frequency receiver-bias modelling.
        //
        // GLONASS measurements remain available to the local GNSS/VINS
        // backend; they are excluded only from the cooperative DD layer.
        if (sys == SYS_GPS ||
            sys == SYS_GAL ||
            sys == SYS_BDS) {
            sats_by_system[sys].insert(sat_id);
        }
    }

    int successful_dd = 0;
    int failed_dd = 0;

    ROS_INFO("DD constellation groups: GPS=%zu GLO=%zu GAL=%zu BDS=%zu",
             sats_by_system[SYS_GPS].size(),
             sats_by_system[SYS_GLO].size(),
             sats_by_system[SYS_GAL].size(),
             sats_by_system[SYS_BDS].size());

    for (const auto& sys_group : sats_by_system) {
        const uint32_t sys = sys_group.first;
        const std::set<int>& system_sats = sys_group.second;

        // At least two common satellites are required to form one DD.
        if (system_sats.size() < 2) {
            ROS_DEBUG("Skipping constellation %u: only %zu common satellite(s)",
                      sys, system_sats.size());
            continue;
        }

        const int ref_sat =
            selectReferenceSatellite(system_sats, obs1_list);

        if (ref_sat < 0) {
            ROS_WARN("Failed to select reference satellite for constellation %u",
                     sys);
            continue;
        }

        ROS_INFO("DD system %u: selected reference satellite %d from %zu satellites",
                 sys, ref_sat, system_sats.size());

        for (int target_sat : system_sats) {
            if (target_sat == ref_sat) {
                continue;
            }

            try {
                ObsPtr obs_ref_agent1 = nullptr;
                ObsPtr obs_ref_agent2 = nullptr;
                ObsPtr obs_target_agent1 = nullptr;
                ObsPtr obs_target_agent2 = nullptr;

                for (const auto& obs : obs1_list) {
                    if (!obs) continue;
                    if (static_cast<int>(obs->sat) == ref_sat)
                        obs_ref_agent1 = obs;
                    if (static_cast<int>(obs->sat) == target_sat)
                        obs_target_agent1 = obs;
                }

                for (const auto& obs : obs2_list) {
                    if (!obs) continue;
                    if (static_cast<int>(obs->sat) == ref_sat)
                        obs_ref_agent2 = obs;
                    if (static_cast<int>(obs->sat) == target_sat)
                        obs_target_agent2 = obs;
                }

                if (!obs_ref_agent1 ||
                    !obs_ref_agent2 ||
                    !obs_target_agent1 ||
                    !obs_target_agent2) {
                    ROS_WARN("Missing observations for DD pair (%d, %d)",
                             ref_sat, target_sat);
                    failed_dd++;
                    continue;
                }

                // Defensive invariant: reference and target must belong
                // to exactly the same constellation.
                if (satsys(ref_sat, NULL) != satsys(target_sat, NULL)) {
                    ROS_ERROR("Cross-constellation DD blocked unexpectedly: "
                              "ref=%d target=%d",
                              ref_sat, target_sat);
                    failed_dd++;
                    continue;
                }

                DoubleDifferenceObs dd_obs;
                dd_obs.timestamp = slot.timestamp;
                dd_obs.master_agent_id = agent1_id;
                dd_obs.secondary_agent_id = agent2_id;

                if (computeDoubleDifferenceWithEphemeris(
                        obs_ref_agent1, obs_ref_agent2,
                        obs_target_agent1, obs_target_agent2,
                        agent1_id, agent2_id, dd_obs))
                {
                    dd_obs.network_delay = network_delay;

                    ROS_INFO("DD SUCCESS: sats(%d,%d), sys=%u, "
                             "psr_dd=%.3f, "
                             "sigmas=(%.3f,%.3f,%.3f,%.3f), "
                             "sat1_pos_norm=%.1f, sat2_pos_norm=%.1f",
                             ref_sat,
                             target_sat,
                             sys,
                             dd_obs.psr_dd,
                             dd_obs.sigma_ref_master_m,
                             dd_obs.sigma_ref_peer_m,
                             dd_obs.sigma_tar_master_m,
                             dd_obs.sigma_tar_peer_m,
                             dd_obs.sat1_pos_ecef.norm(),
                             dd_obs.sat2_pos_ecef.norm());

                    {
                        std::lock_guard<std::mutex> lock(dd_mutex_);
                        computed_dd_observations_.push_back(dd_obs);
                        total_dd_generated_++;
                    }

                    successful_dd++;
                }
                else {
                    ROS_WARN("DD FAILED: sys=%u sats(%d,%d) "
                             "(computation failed)",
                             sys, ref_sat, target_sat);
                    failed_dd++;
                }
            }
            catch (const std::exception& e) {
                ROS_ERROR("DD computation exception for sys=%u sats(%d,%d): %s",
                          sys, ref_sat, target_sat, e.what());
                failed_dd++;
            }
        }
    }

    ROS_INFO("=== DD computation complete: %d successful, %d failed ===",
             successful_dd, failed_dd);
}

bool RealTimeDDProcessor::computeSingleDD(
    const std::vector<ObsPtr>& obs1_list, 
    const std::vector<ObsPtr>& obs2_list,
    int ref_sat, int target_sat, 
    DoubleDifferenceObs& dd_obs)
{
    // 找到对应的观测数据
    ObsPtr obs_ref_agent1 = nullptr, obs_ref_agent2 = nullptr;
    ObsPtr obs_target_agent1 = nullptr, obs_target_agent2 = nullptr;
    
    // Agent 1 的观测
    for (const auto& obs : obs1_list) {
        if (static_cast<int>(obs->sat) == ref_sat) obs_ref_agent1 = obs;
        if (static_cast<int>(obs->sat) == target_sat) obs_target_agent1 = obs;
    }
    
    // Agent 2 的观测
    for (const auto& obs : obs2_list) {
        if (static_cast<int>(obs->sat) == ref_sat) obs_ref_agent2 = obs;
        if (static_cast<int>(obs->sat) == target_sat) obs_target_agent2 = obs;
    }
    
    if (!obs_ref_agent1 || !obs_ref_agent2 || !obs_target_agent1 || !obs_target_agent2) {
        throw DDProcessorException("Missing observations for DD computation");
    }
    
    // 获取L1频率索引
    int freq_idx = -1;
    L1_freq(obs_ref_agent1, &freq_idx);
    if (freq_idx < 0) {
        throw DDProcessorException("No L1 frequency found in observations");
    }
    
    try {
        // 计算双差（钟差在双差中被消除）
        double psr_ref_sd = obs_ref_agent1->psr[freq_idx] - obs_ref_agent2->psr[freq_idx];
        double psr_target_sd = obs_target_agent1->psr[freq_idx] - obs_target_agent2->psr[freq_idx];
        dd_obs.psr_dd = psr_ref_sd - psr_target_sd;
        
        dd_obs.sat1_id = ref_sat;
        dd_obs.sat2_id = target_sat;
        dd_obs.quality_score = assessDDQuality(dd_obs);
        
        return true;
        
    } catch (const std::exception& e) {
        throw DDProcessorException("DD computation failed: " + std::string(e.what()));
    }
}

int RealTimeDDProcessor::selectReferenceSatellite(
    const std::set<int>& common_sats,
    const std::vector<ObsPtr>& obs_list)
{
    if (common_sats.empty()) {
        return -1;
    }

    // Select the satellite with the smallest valid receiver-reported
    // pseudorange standard deviation on the actual L1-like frequency
    // used by the DD pipeline.
    //
    // No constellation-specific exclusion is applied here: this
    // function is called separately for each constellation group.
    int best_sat = *common_sats.begin();
    double best_sigma = std::numeric_limits<double>::infinity();
    bool found_valid_sigma = false;

    for (int sat_id : common_sats) {
        for (const auto& obs : obs_list) {
            if (!obs || static_cast<int>(obs->sat) != sat_id) {
                continue;
            }

            int freq_idx = -1;
            L1_freq(obs, &freq_idx);

            if (freq_idx >= 0 &&
                freq_idx < static_cast<int>(obs->psr_std.size())) {

                const double sigma = obs->psr_std[freq_idx];

                if (std::isfinite(sigma) &&
                    sigma > 0.0 &&
                    sigma < best_sigma) {
                    best_sigma = sigma;
                    best_sat = sat_id;
                    found_valid_sigma = true;
                }
            }

            break;
        }
    }

    if (!found_valid_sigma) {
        ROS_WARN("No valid pseudorange std found for reference selection; "
                 "falling back to satellite %d", best_sat);
    }

    return best_sat;
}


std::vector<DoubleDifferenceObs> RealTimeDDProcessor::getAvailableDDObservations(
    double current_time, double time_window)
{
    std::lock_guard<std::mutex> lock(dd_mutex_);
    
    std::vector<DoubleDifferenceObs> available_obs;
    
    for (const auto& dd_obs : computed_dd_observations_) {
        if (std::abs(dd_obs.timestamp - current_time) <= time_window) {
            available_obs.push_back(dd_obs);
        }
    }
    
    // 清理过期的观测
    computed_dd_observations_.erase(
        std::remove_if(computed_dd_observations_.begin(), 
                      computed_dd_observations_.end(),
                      [current_time, time_window](const DoubleDifferenceObs& obs) {
                          return std::abs(obs.timestamp - current_time) > time_window * 2;
                      }),
        computed_dd_observations_.end());
    
    return available_obs;
}

void RealTimeDDProcessor::inputAgentData(const AgentGnssData& agent_data)
{
    ROS_INFO("Receiving Agent %d data: %zu started, time=%.6f", 
             agent_data.agent_id, 
             agent_data.observations.size(), 
             agent_data.timestamp);
    processRealtimeObservations(
        agent_data.agent_id,
        agent_data.observations,
        agent_data.ephemeris,
        agent_data.timestamp,
        agent_data.arrival_time);
}

std::vector<DoubleDifferenceObs> RealTimeDDProcessor::processAvailableData()
{
    return getAvailableDDObservations(ros::Time::now().toSec());
}

bool RealTimeDDProcessor::checkTimeSynchronization(
    const AgentGnssData& data1, 
    const AgentGnssData& data2) const
{
    double time_diff = std::abs(data1.timestamp - data2.timestamp);
    return time_diff <= time_sync_threshold_;
}

bool RealTimeDDProcessor::computeDoubleDifferenceWithEphemeris(
    const ObsPtr& obs_ref_agent1, const ObsPtr& obs_ref_agent2,
    const ObsPtr& obs_tar_agent1, const ObsPtr& obs_tar_agent2,
    int agent1_id, int agent2_id,
    DoubleDifferenceObs& dd_obs) 
{
    std::lock_guard<std::mutex> lock(data_mutex_); // 保护星历访问
    
    // 1. 获取星历 (我们只需要主agent的星历，因为之前已经做了共享)
    auto ephem_ref = agent_ephem_managers_[agent1_id]->getBestEphemeris(
        obs_ref_agent1->sat, time2sec(obs_ref_agent1->time));
    auto ephem_tar = agent_ephem_managers_[agent1_id]->getBestEphemeris(
        obs_tar_agent1->sat, time2sec(obs_tar_agent1->time));
    
    // 2. 检查星历有效性
    if (!ephem_ref || !ephem_tar) {
        ROS_WARN("Agent %d missing ephemeris for sats (%d,%d)", 
                agent1_id, obs_ref_agent1->sat, obs_tar_agent1->sat);
        return false;
    }
    
    // 3. 计算卫星位置
    Eigen::Vector3d sat_ref_pos, sat_tar_pos;
    
    // 计算参考卫星位置
    if (satsys(obs_ref_agent1->sat, NULL) == SYS_GLO) {
        sat_ref_pos = geph2pos(obs_ref_agent1->time, 
            std::dynamic_pointer_cast<GloEphem>(ephem_ref), NULL);
    } else {
        sat_ref_pos = eph2pos(obs_ref_agent1->time, 
            std::dynamic_pointer_cast<Ephem>(ephem_ref), NULL);
    }
    
    // 计算目标卫星位置
    if (satsys(obs_tar_agent1->sat, NULL) == SYS_GLO) {
        sat_tar_pos = geph2pos(obs_tar_agent1->time, 
            std::dynamic_pointer_cast<GloEphem>(ephem_tar), NULL);
    } else {
        sat_tar_pos = eph2pos(obs_tar_agent1->time, 
            std::dynamic_pointer_cast<Ephem>(ephem_tar), NULL);
    }

    // 检查计算结果是否有效
    if (sat_ref_pos.norm() < 1e6 || sat_tar_pos.norm() < 1e6) {
        ROS_WARN("Failed to compute valid satellite positions for sats (%d,%d)", 
                obs_ref_agent1->sat, obs_tar_agent1->sat);
        return false;
    }
    
    // 4. 将计算出的卫星位置存入结果结构体
    dd_obs.sat1_pos_ecef = sat_ref_pos;
    dd_obs.sat2_pos_ecef = sat_tar_pos;
    
    // 5. Compute DD using an independently selected primary-band
    // observation index for each receiver/satellite observation.
    //
    // IMPORTANT:
    // L1_freq() returns an index local to each Obs::freqs vector.
    // Therefore an index obtained from one Obs must not be reused for
    // another receiver or another satellite.
    int idx_ref_master = -1;
    int idx_ref_peer   = -1;
    int idx_tar_master = -1;
    int idx_tar_peer   = -1;

    const double freq_ref_master =
        L1_freq(obs_ref_agent1, &idx_ref_master);
    const double freq_ref_peer =
        L1_freq(obs_ref_agent2, &idx_ref_peer);
    const double freq_tar_master =
        L1_freq(obs_tar_agent1, &idx_tar_master);
    const double freq_tar_peer =
        L1_freq(obs_tar_agent2, &idx_tar_peer);

    // Each frequency index is local to its own Obs object.
    // Reject the DD unless all four observations contain a valid
    // primary-band pseudorange entry.
    if (idx_ref_master < 0 ||
        idx_ref_peer   < 0 ||
        idx_tar_master < 0 ||
        idx_tar_peer   < 0 ||
        !std::isfinite(freq_ref_master) ||
        !std::isfinite(freq_ref_peer) ||
        !std::isfinite(freq_tar_master) ||
        !std::isfinite(freq_tar_peer) ||
        freq_ref_master <= 0.0 ||
        freq_ref_peer   <= 0.0 ||
        freq_tar_master <= 0.0 ||
        freq_tar_peer   <= 0.0)
    {
        return false;
    }

    auto valid_obs_index =
        [](const ObsPtr& obs, int idx) -> bool
    {
        return obs &&
               idx >= 0 &&
               idx < static_cast<int>(obs->freqs.size()) &&
               idx < static_cast<int>(obs->psr.size()) &&
               idx < static_cast<int>(obs->psr_std.size()) &&
               idx < static_cast<int>(obs->code.size());
    };

    if (!valid_obs_index(obs_ref_agent1, idx_ref_master) ||
        !valid_obs_index(obs_ref_agent2, idx_ref_peer)   ||
        !valid_obs_index(obs_tar_agent1, idx_tar_master) ||
        !valid_obs_index(obs_tar_agent2, idx_tar_peer))
    {
        return false;
    }

    // I04: Read C/N0 using the same per-observation frequency index as
    // the pseudorange DD. This keeps four receiver/satellite readings distinct.
    auto read_dd_cn0 = [](const ObsPtr& obs, int idx) -> double
    {
        if (!obs || idx < 0 || idx >= static_cast<int>(obs->CN0.size()))
            return -1.0;
        const double cn0 = obs->CN0[idx];
        return (std::isfinite(cn0) && cn0 > 0.0) ? cn0 : -1.0;
    };
    dd_obs.cn0_ref_master_dbhz = read_dd_cn0(obs_ref_agent1, idx_ref_master);
    dd_obs.cn0_ref_peer_dbhz   = read_dd_cn0(obs_ref_agent2, idx_ref_peer);
    dd_obs.cn0_tar_master_dbhz = read_dd_cn0(obs_tar_agent1, idx_tar_master);
    dd_obs.cn0_tar_peer_dbhz   = read_dd_cn0(obs_tar_agent2, idx_tar_peer);

    const uint8_t code_ref_master =
        obs_ref_agent1->code[idx_ref_master];
    const uint8_t code_ref_peer =
        obs_ref_agent2->code[idx_ref_peer];
    const uint8_t code_tar_master =
        obs_tar_agent1->code[idx_tar_master];
    const uint8_t code_tar_peer =
        obs_tar_agent2->code[idx_tar_peer];

    // All four observations of one pseudorange DD must use the same
    // signal code. Phase-2F validation confirmed this invariant for
    // all accepted GPS/GLO/BDS DD observations in the audited window.
    if (code_ref_master != code_ref_peer ||
        code_ref_master != code_tar_master ||
        code_ref_master != code_tar_peer)
    {
        return false;
    }

    const uint32_t dd_sys =
        satsys(obs_ref_agent1->sat, NULL);

    // Defensive safeguard: GLONASS is intentionally not used by the
    // cooperative DD layer because FDMA can leave receiver-dependent
    // inter-frequency code biases after satellite differencing.
    if (dd_sys == SYS_GLO)
    {
        return false;
    }

    const double psr_ref_sd =
        obs_ref_agent1->psr[idx_ref_master] -
        obs_ref_agent2->psr[idx_ref_peer];

    const double psr_tar_sd =
        obs_tar_agent1->psr[idx_tar_master] -
        obs_tar_agent2->psr[idx_tar_peer];

    dd_obs.psr_dd = psr_ref_sd - psr_tar_sd;

    // Preserve constellation and the four receiver-reported
    // pseudorange standard deviations [m], each using the index
    // selected from its own observation.
    dd_obs.constellation =
        static_cast<int>(dd_sys);

    auto get_psr_std =
        [](const ObsPtr& obs, int idx) -> double
    {
        if (!obs ||
            idx < 0 ||
            idx >= static_cast<int>(obs->psr_std.size()))
        {
            return -1.0;
        }

        const double sigma = obs->psr_std[idx];

        if (!std::isfinite(sigma) || sigma <= 0.0)
        {
            return -1.0;
        }

        return sigma;
    };

    dd_obs.sigma_ref_master_m =
        get_psr_std(obs_ref_agent1, idx_ref_master);

    dd_obs.sigma_ref_peer_m =
        get_psr_std(obs_ref_agent2, idx_ref_peer);

    dd_obs.sigma_tar_master_m =
        get_psr_std(obs_tar_agent1, idx_tar_master);

    dd_obs.sigma_tar_peer_m =
        get_psr_std(obs_tar_agent2, idx_tar_peer);

    // 6. 填充其余信息
    dd_obs.sat1_id = obs_ref_agent1->sat;
    dd_obs.sat2_id = obs_tar_agent1->sat;
    dd_obs.quality_score = assessDDQuality(dd_obs);
    
    return true;
}

double RealTimeDDProcessor::assessDDQuality(const DoubleDifferenceObs& dd_obs) const
{
    double psr_dd_magnitude = std::abs(dd_obs.psr_dd);
    
    if (psr_dd_magnitude < 10.0) return 1.0;
    else if (psr_dd_magnitude < 30.0) return 0.8;
    else if (psr_dd_magnitude < 50.0) return 0.6;
    else if (psr_dd_magnitude < 100.0) return 0.4;
    else return 0.2;
}

void RealTimeDDProcessor::cleanupOldData(double current_time, double max_age)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // 清理时间对齐缓存
    auto old_buffer_size = time_aligned_buffer_.size();
    time_aligned_buffer_.erase(
        std::remove_if(time_aligned_buffer_.begin(),
                      time_aligned_buffer_.end(),
                      [current_time, max_age](const TimeAlignedObs& obs) {
                          return (current_time - obs.timestamp) > max_age;
                      }),
        time_aligned_buffer_.end());
    
    if (time_aligned_buffer_.size() != old_buffer_size) {
        ROS_INFO("Cleaned up %zu old entries from time-aligned buffer", 
                old_buffer_size - time_aligned_buffer_.size());
    }
    
    // 清理agent数据缓存
    for (auto& agent_buffer : agent_data_buffer_) {
        auto& buffer = agent_buffer.second;
        while (!buffer.empty() && (current_time - buffer.front().timestamp) > max_age) {
            buffer.pop_front();
        }
    }
    
    last_cleanup_time_ = current_time;
}

void RealTimeDDProcessor::getStatistics(int& total_observations, int& valid_dd_count, 
                                       double& avg_quality) const
{
    std::lock_guard<std::mutex> lock(dd_mutex_);
    
    total_observations = 0;
    for (const auto& agent_buffer : agent_data_buffer_) {
        for (const auto& data : agent_buffer.second) {
            total_observations += data.observations.size();
        }
    }
    
    valid_dd_count = total_dd_generated_;
    
    if (!computed_dd_observations_.empty()) {
        double sum_quality = 0;
        for (const auto& dd : computed_dd_observations_) {
            sum_quality += dd.quality_score;
        }
        avg_quality = sum_quality / computed_dd_observations_.size();
    } else {
        avg_quality = 0.0;
    }
}