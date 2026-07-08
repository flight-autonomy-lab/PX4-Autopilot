#pragma once
#include "FlightTask.hpp"
#include <lib/geo/geo.h>

class FlightTaskTerminalGuidance : public FlightTask
{
public:
    FlightTaskTerminalGuidance() = default;
    virtual ~FlightTaskTerminalGuidance() = default;

    bool activate(const trajectory_setpoint_s &last_setpoint) override;
    bool update() override;

private:
    MapProjection _target_projection{};
    
    // 📍 테스트용 고정 GPS 좌표 (Gazebo 기본 이륙 지점 근처)
    const double _target_lat = 47.397742;
    const double _target_lon = 8.545594;
    const float  _target_alt_amsl = 500.0f;
};
