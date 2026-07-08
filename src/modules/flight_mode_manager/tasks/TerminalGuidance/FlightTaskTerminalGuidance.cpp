/****************************************************************************
 *
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

/**
 * @file FlightTaskTerminalGuidance.cpp
 */

#include "FlightTaskTerminalGuidance.hpp"

using namespace matrix;

bool FlightTaskTerminalGuidance::activate(const trajectory_setpoint_s &last_setpoint)
{
	// 1. 부모 클래스 활성화 호출 (기본 데이터 필터 및 상태 갱신)
	bool ret = FlightTask::activate(last_setpoint);

	// 2. 현재 기체의 GPS 기준점 존재 여부 확인 (SITL에서 가장 빈번한 실패 원인)
	if (!_geo_projection.isInitialized()) {
		PX4_ERR("Terminal: Global reference not initialized! Wait for GPS lock.");
		return false; 
	}

	// 3. 우리 태스크만의 GPS 기준점 초기화
	_target_projection.initReference(_geo_projection.getProjectionReferenceLat(),
					_geo_projection.getProjectionReferenceLon());

	// 4. 초기화 성공 여부 확인
	const bool init_res = _target_projection.isInitialized();

	if (!init_res) {
		PX4_ERR("Terminal: GPS Projection Init FAILED!");
	} else {
		PX4_INFO("Terminal: GPS Reference Init SUCCESS. Ready to guide.");
	}

	return ret && init_res;
}

bool FlightTaskTerminalGuidance::update()
{
	// 현재 위치(_position), 속도(_velocity) 등 부모 데이터 갱신
	bool ret = FlightTask::update();

	// 1. GPS 타겟 -> 로컬 NED 좌표 변환
	Vector3f target_pos_local;
	_target_projection.project(_target_lat, _target_lon, target_pos_local(0), target_pos_local(1));
	
	// 고도 계산 (NED 좌표계: Down 방향이 +)
	target_pos_local(2) = -(_target_alt_amsl - _global_local_alt0);

	// 2. 현재 위치와의 오차 벡터 계산
	Vector3f pos_error = target_pos_local - _position;
	
	// 3. P-제어 기반 속도 생성 (Gain: 0.5f)
	_velocity_setpoint = pos_error * 0.5f;

	// 4. 물리적 속도 제한 (최대 5m/s)
	const float max_speed = 5.0f;

	if (_velocity_setpoint.length() > max_speed) {
		_velocity_setpoint = _velocity_setpoint.normalized() * max_speed;
	}

	// 5. 제어 제약 조건 설정 (제어권 명시)
	// PX4 Position Controller에게 유효한 속도 명령이 있음을 전달합니다.
	_setDefaultConstraints(); 

	// 🔄 디버깅용: 1초 간격으로 타겟과의 거리 출력
	static int log_counter = 0;
	if (log_counter++ % 50 == 0) {
		PX4_INFO("Terminal: Guidance Active. Target Dist: %.2f m", (double)pos_error.length());
	}

	return ret;
}
