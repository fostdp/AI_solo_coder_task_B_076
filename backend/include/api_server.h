#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <httplib.h>

#include "common.h"

class ApiServer {
public:
    explicit ApiServer(uint16_t port = 8080);
    ~ApiServer();

    ApiServer(const ApiServer&) = delete;
    ApiServer& operator=(const ApiServer&) = delete;

    bool start();
    void stop();
    bool isRunning() const;
    uint16_t getPort() const;

    using TurbineListCallback = std::function<std::vector<uint8_t>()>;
    using CavitationStatusCallback = std::function<CavitationStatus(uint8_t)>;
    using CavitationHistoryCallback = std::function<std::vector<CavitationStatus>(uint8_t, uint8_t)>;
    using FatigueInfoCallback = std::function<FatigueDamage(uint8_t, uint8_t)>;
    using SpectrumCallback = std::function<SpectrumFeature(uint8_t, uint8_t)>;
    using WaterfallCallback = std::function<std::vector<SpectrumFeature>(uint8_t, uint8_t, int)>;
    using AlarmListCallback = std::function<std::vector<AlarmRecord>(AlarmSeverity)>;
    using ConfigCallback = std::function<std::string()>;
    using RealtimeCallback = std::function<void(uint8_t, std::function<void(const CavitationStatus&)>)>;

    using GuideVaneCommandCallback = std::function<std::vector<GuideVaneCommand>()>;
    using GuideVaneSingleCallback = std::function<GuideVaneCommand(uint8_t)>;
    using RobotPathCallback = std::function<std::vector<RobotPathPlan>()>;
    using RobotPathSingleCallback = std::function<RobotPathPlan(uint8_t)>;
    using PlantScheduleCallback = std::function<PlantSchedule()>;
    using PlantScheduleOptimizeCallback = std::function<PlantSchedule(float)>;
    using AcousticSignaturesCallback = std::function<std::vector<AcousticSignature>()>;
    using AcousticClassifyCallback = std::function<AcousticClusterResult(const std::vector<float>&)>;
    using AcousticCentroidsCallback = std::function<std::vector<std::vector<float>>()>;

    void setTurbineListHandler(TurbineListCallback cb);
    void setCavitationStatusHandler(CavitationStatusCallback cb);
    void setCavitationHistoryHandler(CavitationHistoryCallback cb);
    void setFatigueInfoHandler(FatigueInfoCallback cb);
    void setSpectrumHandler(SpectrumCallback cb);
    void setWaterfallHandler(WaterfallCallback cb);
    void setAlarmListHandler(AlarmListCallback cb);
    void setConfigHandler(ConfigCallback cb);
    void setRealtimeHandler(RealtimeCallback cb);

    void setGuideVaneCommandsHandler(GuideVaneCommandCallback cb);
    void setGuideVaneSingleHandler(GuideVaneSingleCallback cb);
    void setRobotPathsHandler(RobotPathCallback cb);
    void setRobotPathSingleHandler(RobotPathSingleCallback cb);
    void setPlantScheduleHandler(PlantScheduleCallback cb);
    void setPlantScheduleOptimizeHandler(PlantScheduleOptimizeCallback cb);
    void setAcousticSignaturesHandler(AcousticSignaturesCallback cb);
    void setAcousticClassifyHandler(AcousticClassifyCallback cb);
    void setAcousticCentroidsHandler(AcousticCentroidsCallback cb);

private:
    void registerRoutes();
    std::string serializeCavitationStatus(const CavitationStatus& status);
    std::string serializeFatigueDamage(const FatigueDamage& damage);
    std::string serializeSpectrumFeature(const SpectrumFeature& feature);
    std::string serializeAlarmRecord(const AlarmRecord& alarm);
    std::string serializeGuideVaneCommand(const GuideVaneCommand& cmd);
    std::string serializeRobotPathPlan(const RobotPathPlan& plan);
    std::string serializePlantSchedule(const PlantSchedule& schedule);
    std::string serializeAcousticSignature(const AcousticSignature& sig);
    std::string serializeAcousticClusterResult(const AcousticClusterResult& result);

    uint16_t port_;
    std::unique_ptr<httplib::Server> server_;
    std::thread server_thread_;

    TurbineListCallback turbine_list_cb_;
    CavitationStatusCallback cavitation_status_cb_;
    CavitationHistoryCallback cavitation_history_cb_;
    FatigueInfoCallback fatigue_info_cb_;
    SpectrumCallback spectrum_cb_;
    WaterfallCallback waterfall_cb_;
    AlarmListCallback alarm_list_cb_;
    ConfigCallback config_cb_;
    RealtimeCallback realtime_cb_;

    GuideVaneCommandCallback guide_vane_commands_cb_;
    GuideVaneSingleCallback guide_vane_single_cb_;
    RobotPathCallback robot_paths_cb_;
    RobotPathSingleCallback robot_path_single_cb_;
    PlantScheduleCallback plant_schedule_cb_;
    PlantScheduleOptimizeCallback plant_schedule_optimize_cb_;
    AcousticSignaturesCallback acoustic_signatures_cb_;
    AcousticClassifyCallback acoustic_classify_cb_;
    AcousticCentroidsCallback acoustic_centroids_cb_;
};
