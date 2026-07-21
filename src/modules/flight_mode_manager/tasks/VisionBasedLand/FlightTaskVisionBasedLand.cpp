/****************************************************************************
 *
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

/**
 * @file FlightTaskVisionBasedLand.cpp
 */

#include "FlightTaskVisionBasedLand.hpp"

#include <float.h>
#include <mathlib/mathlib.h>

using namespace matrix;
using namespace time_literals;

namespace
{
constexpr float KI_RATIO = 0.10f;
constexpr float ALIGN_HOLD_TIME_S = 0.35f;
constexpr float TARGET_TIMEOUT_S = 0.60f;
constexpr float TARGET_LOST_ABORT_S = 8.0f;
constexpr float TOUCHDOWN_HOLD_TIME_S = 1.0f;
constexpr float INTEGRAL_VEL_LIMIT_SCALE = 0.40f;
constexpr float MAX_INTEGRATION_DT_S = 0.20f;
constexpr float ALTITUDE_GATE_M = 0.30f;
}

bool FlightTaskVisionBasedLand::activate(const trajectory_setpoint_s &last_setpoint)
{
	FlightTask::activate(last_setpoint);

	_phase = VblPhase::WAIT_TARGET;
	_vertical_descent_latched = false;
	resetGateTimer();
	resetTouchdownTimer();

	_target_detected = false;
	_target_stale = true;
	_error_x_px = NAN;
	_error_y_px = NAN;
	_last_target_timestamp_us = 0;
	_target_lost_start_us = 0;
	resetImageIntegrator();
	_last_sign_x = normalizedSign(_param_vbl_sign_x.get());
	_last_sign_y = normalizedSign(_param_vbl_sign_y.get());
	_target_heading_valid = false;
	_target_heading_error_rad = NAN;
	_last_heading_timestamp_us = 0;
	_landing_point_valid = false;
	_landing_x = NAN;
	_landing_y = NAN;
	_landing_yaw = NAN;
	resetHoldAltitude();
	_last_image_kp = NAN;
	_last_image_ki = NAN;
	_last_image_velocity_unclamped_norm = NAN;
	_last_image_velocity_clamped_norm = NAN;
	_last_image_velocity_saturated = false;

	setZeroVelocity();

	PX4_DEBUG("VisionBasedLand: irlock LANDING_TARGET input armed");

	return true;
}

bool FlightTaskVisionBasedLand::update()
{
	FlightTask::update();

	_vehicle_status_sub.update();
	_vehicle_land_detected_sub.update();
	updateTargetIrlock();
	updateTargetHeading();

	const hrt_abstime now = hrt_absolute_time();
	const hrt_abstime target_timeout_us = static_cast<hrt_abstime>(TARGET_TIMEOUT_S * 1_s);
	const hrt_abstime lost_abort_us = static_cast<hrt_abstime>(TARGET_LOST_ABORT_S * 1_s);

	_target_stale = (_last_target_timestamp_us == 0) || (now - _last_target_timestamp_us > target_timeout_us);
	const bool target_valid = _target_detected && !_target_stale && PX4_ISFINITE(_error_x_px) && PX4_ISFINITE(_error_y_px);
	const float altitude_agl = getAltitudeAboveGround();
	const bool landed = _vehicle_land_detected_sub.get().landed;
	float lost_time_s = 0.0f;
	float heading_age_s = NAN;

	// _error_x_px/_error_y_px names are retained internally, but they now contain irlock_report
	// pos_x/pos_y tan-angle-like offsets from MAVLink LANDING_TARGET, not pixels.
	const Vector2f approach_error = target_valid ? Vector2f{_error_x_px, _error_y_px} : Vector2f{};
	const Vector2f align_error = target_valid ?
				     Vector2f{_error_x_px - _param_vbl_ref_x.get(), _error_y_px - _param_vbl_ref_y.get()} : Vector2f{};
	const bool approach_error_valid = PX4_ISFINITE(approach_error(0)) && PX4_ISFINITE(approach_error(1));
	const bool align_error_valid = PX4_ISFINITE(align_error(0)) && PX4_ISFINITE(align_error(1));
	const bool local_xy_valid = _sub_vehicle_local_position.get().xy_valid
				    && PX4_ISFINITE(_position(0))
				    && PX4_ISFINITE(_position(1));
	const bool local_z_valid = _sub_vehicle_local_position.get().z_valid && PX4_ISFINITE(_position(2));
	const float altitude_error = PX4_ISFINITE(altitude_agl) ? altitude_agl - _param_vbl_ref_alt.get() : NAN;
	const bool heading_stale = (_last_heading_timestamp_us == 0) || (now - _last_heading_timestamp_us > target_timeout_us);
	const bool heading_valid = _target_heading_valid && !heading_stale && PX4_ISFINITE(_target_heading_error_rad);
	const float heading_error_rad = heading_valid ? _target_heading_error_rad : NAN;
	const float signed_heading_error_rad = heading_valid ?
					       foldAxisHeadingError(static_cast<float>(normalizedSign(_param_vbl_yaw_sign.get())) * heading_error_rad) : NAN;
	const float yaw_gate_rad = math::radians(math::constrain(_param_vbl_yaw_gate.get(), 1.0f, 30.0f));
	bool yaw_aligned = false;

	if (_last_heading_timestamp_us != 0) {
		heading_age_s = (now - _last_heading_timestamp_us) * 1e-6f;
	}

	float v_right = 0.0f;
	float v_forward = 0.0f;
	Vector2f velocity_body{};
	float v_down = 0.0f;
	bool gate_ok = false;
	bool xy_aligned = false;
	bool altitude_aligned = false;
	bool fully_aligned = false;
	float gate_age_s = 0.0f;

	const bool target_required = !_vertical_descent_latched
				     && _phase != VblPhase::LAND_DESCENT
				     && _phase != VblPhase::TOUCHDOWN
				     && _phase != VblPhase::FINISHED;

	if (!target_valid && target_required) {
		resetGateTimer();
		resetHoldAltitude();
		resetImageIntegrator();
		_vertical_descent_latched = false;

		if (_target_lost_start_us == 0) {
			_target_lost_start_us = now;
		}

		lost_time_s = (now - _target_lost_start_us) * 1e-6f;

		if ((now - _target_lost_start_us) >= lost_abort_us) {
			_phase = VblPhase::ABORT;
			setZeroVelocity();
			_setDefaultConstraints();
			logStatus(now, gate_ok, xy_aligned, altitude_aligned, fully_aligned,
				  yaw_aligned, heading_valid, heading_age_s, gate_age_s,
				  approach_error(0), approach_error(1), heading_error_rad, signed_heading_error_rad,
				  v_forward, v_right, v_down, lost_time_s, altitude_agl, altitude_error, landed);
			return true;
		}

		_phase = VblPhase::WAIT_TARGET;
		setZeroVelocity();
		_setDefaultConstraints();
		logStatus(now, gate_ok, xy_aligned, altitude_aligned, fully_aligned,
			  yaw_aligned, heading_valid, heading_age_s, gate_age_s,
			  approach_error(0), approach_error(1), heading_error_rad, signed_heading_error_rad,
			  v_forward, v_right, v_down, lost_time_s, altitude_agl, altitude_error, landed);
		return true;

	} else if (target_valid) {
		_target_lost_start_us = 0;

		if (_phase == VblPhase::ABORT) {
			_phase = VblPhase::APPROACH_ALIGN;
		}
	}

	switch (_phase) {
	case VblPhase::WAIT_TARGET:
		resetImageIntegrator();

		if (target_valid) {
			_phase = VblPhase::APPROACH_ALIGN;

			if (!approach_error_valid || !PX4_ISFINITE(altitude_agl)) {
				_phase = VblPhase::ABORT;
				setZeroVelocity();
				break;
			}

			if (PX4_ISFINITE(altitude_agl) && altitude_agl <= _param_vbl_ref_alt.get()) {
				_phase = VblPhase::HOLD_REF_ALT_ALIGN;
				resetImageIntegrator();
				resetGateTimer();

				if (!latchHoldAltitude()) {
					_phase = VblPhase::ABORT;
					setZeroVelocity();
					break;
				}

				if (!generateImageAlignmentVelocity(align_error, _param_vbl_xy_gain.get(),
								    KI_RATIO * _param_vbl_xy_gain.get(),
								    _param_vbl_max_xy_vel.get(), _deltatime, velocity_body)) {
					_phase = VblPhase::ABORT;
					setZeroVelocity();
					break;
				}

				v_forward = velocity_body(0);
				v_right = velocity_body(1);
				if (!setHoldAltitudeVelocityBody(v_forward, v_right)) {
					_phase = VblPhase::ABORT;
					setZeroVelocity();
				}

				break;
			}

			const float approach_gain_scale = _param_vbl_app_scale.get();

			if (!local_xy_valid
			    || !generateImageAlignmentVelocity(approach_error, approach_gain_scale * _param_vbl_xy_gain.get(),
							      approach_gain_scale * KI_RATIO * _param_vbl_xy_gain.get(),
							      _param_vbl_max_xy_vel.get(), _deltatime, velocity_body)) {
				_phase = VblPhase::ABORT;
				setZeroVelocity();
				break;
			}

			v_forward = velocity_body(0);
			v_right = velocity_body(1);
			// Before the reference altitude, use a weak image correction only to keep the target in the camera FOV.
			// Precision gate timing and landing point latch remain disabled until HOLD_REF_ALT_ALIGN.
			v_down = calculateLandDescentSpeed();
			setVelocityBody(v_forward, v_right, v_down);
			break;
		}

		setZeroVelocity();
		break;

	case VblPhase::APPROACH_ALIGN: {
			if (!target_valid || !approach_error_valid || !PX4_ISFINITE(altitude_agl)) {
				resetImageIntegrator();
				_phase = VblPhase::ABORT;
				setZeroVelocity();
				break;
			}

			if (PX4_ISFINITE(altitude_agl) && altitude_agl <= _param_vbl_ref_alt.get()) {
				_phase = VblPhase::HOLD_REF_ALT_ALIGN;
				resetImageIntegrator();
				resetGateTimer();

				if (!latchHoldAltitude()) {
					_phase = VblPhase::ABORT;
					setZeroVelocity();
					break;
				}

				if (!generateImageAlignmentVelocity(align_error, _param_vbl_xy_gain.get(),
								    KI_RATIO * _param_vbl_xy_gain.get(),
								    _param_vbl_max_xy_vel.get(), _deltatime, velocity_body)) {
					_phase = VblPhase::ABORT;
					setZeroVelocity();
					break;
				}

				v_forward = velocity_body(0);
				v_right = velocity_body(1);
				if (!setHoldAltitudeVelocityBody(v_forward, v_right)) {
					_phase = VblPhase::ABORT;
					setZeroVelocity();
				}

				break;
			}

			const float approach_gain_scale = _param_vbl_app_scale.get();

			if (!local_xy_valid
			    || !generateImageAlignmentVelocity(approach_error, approach_gain_scale * _param_vbl_xy_gain.get(),
							      approach_gain_scale * KI_RATIO * _param_vbl_xy_gain.get(),
							      _param_vbl_max_xy_vel.get(), _deltatime, velocity_body)) {
				resetImageIntegrator();
				_phase = VblPhase::ABORT;
				setZeroVelocity();
				break;
			}

			v_forward = velocity_body(0);
			v_right = velocity_body(1);
			v_down = calculateLandDescentSpeed();
			setVelocityBody(v_forward, v_right, v_down);
		}
		break;

	case VblPhase::HOLD_REF_ALT_ALIGN: {
			if (!target_valid || !align_error_valid || !local_xy_valid || !local_z_valid || !_hold_z_valid
			    || !PX4_ISFINITE(altitude_agl) || !PX4_ISFINITE(_hold_z)) {
				resetImageIntegrator();
				_phase = VblPhase::ABORT;
				setZeroVelocity();
				break;
			}

			xy_aligned = fabsf(align_error(0)) <= _param_vbl_align_gate.get()
				     && fabsf(align_error(1)) <= _param_vbl_align_gate.get();
			altitude_aligned = PX4_ISFINITE(altitude_error) && fabsf(altitude_error) <= ALTITUDE_GATE_M;
			yaw_aligned = heading_valid && PX4_ISFINITE(_yaw) && fabsf(signed_heading_error_rad) <= yaw_gate_rad;
			fully_aligned = xy_aligned && yaw_aligned && altitude_aligned;
			gate_ok = fully_aligned;

			if (xy_aligned) {
				resetImageIntegrator();

				if (!setHoldAltitudeVelocityBody(0.0f, 0.0f)) {
					_phase = VblPhase::ABORT;
					setZeroVelocity();
					break;
				}

				if (heading_valid) {
					applyYawAlignmentSetpoint(signed_heading_error_rad);
				}

				if (!fully_aligned) {
					resetGateTimer();
					break;
				}

				if (_gate_enter_time_us == 0) {
					_gate_enter_time_us = now;
				}

				gate_age_s = (now - _gate_enter_time_us) * 1e-6f;

				if ((now - _gate_enter_time_us) >= static_cast<hrt_abstime>(ALIGN_HOLD_TIME_S * 1_s)) {
					if (latchLandingPoint()) {
						_vertical_descent_latched = true;
						_phase = VblPhase::LAND_DESCENT;
						resetHoldAltitude();
						resetImageIntegrator();
						resetGateTimer();

					} else {
						_phase = VblPhase::ABORT;
						resetImageIntegrator();
						setZeroVelocity();
					}
				}

			} else {
				if (_gate_enter_time_us != 0) {
					resetImageIntegrator();
				}

				resetGateTimer();

				if (!generateImageAlignmentVelocity(align_error, _param_vbl_xy_gain.get(),
								    KI_RATIO * _param_vbl_xy_gain.get(),
								    _param_vbl_max_xy_vel.get(), _deltatime, velocity_body)) {
					_phase = VblPhase::ABORT;
					setZeroVelocity();
					break;
				}

				v_forward = velocity_body(0);
				v_right = velocity_body(1);
				if (!setHoldAltitudeVelocityBody(v_forward, v_right)) {
					_phase = VblPhase::ABORT;
					setZeroVelocity();
					break;
				}

				if (heading_valid) {
					applyYawAlignmentSetpoint(signed_heading_error_rad);
				}
			}

		}
		break;

	case VblPhase::LAND_DESCENT: {
			if (!_landing_point_valid
			    || !_sub_vehicle_local_position.get().xy_valid
			    || !PX4_ISFINITE(_position(0))
			    || !PX4_ISFINITE(_position(1))
			    || !PX4_ISFINITE(altitude_agl)) {
				_phase = VblPhase::ABORT;
				_landing_point_valid = false;
				resetHoldAltitude();
				resetImageIntegrator();
				setZeroVelocity();
				break;
			}

			if (landed) {
				_phase = VblPhase::TOUCHDOWN;
				resetTouchdownTimer();
				v_down = 0.0f;
				setZeroVelocity();
				break;
			}

			v_down = calculateLandDescentSpeed();
			setLandingDescentSetpoint(v_down);
		}
		break;

	case VblPhase::TOUCHDOWN: {
			resetImageIntegrator();

			if (_touchdown_enter_time_us == 0) {
				_touchdown_enter_time_us = now;
			}

			const hrt_abstime touch_hold_us = static_cast<hrt_abstime>(TOUCHDOWN_HOLD_TIME_S * 1_s);

			if ((now - _touchdown_enter_time_us) >= touch_hold_us) {
				_phase = VblPhase::FINISHED;
				setZeroVelocity();
				break;
			}

			v_down = 0.0f;
			setZeroVelocity();
		}
		break;

	case VblPhase::FINISHED:
		// Touchdown is complete inside VisionBasedLand. Keep publishing a valid stop setpoint and let commander
		// arming/disarming policy remain outside this task.
		_landing_point_valid = false;
		resetHoldAltitude();
		resetImageIntegrator();
		setZeroVelocity();
		break;

	case VblPhase::ABORT:
	default:
		// Do not implement a custom failsafe here. Publish a stop setpoint and let PX4 failsafe logic handle mode loss.
		_landing_point_valid = false;
		resetHoldAltitude();
		resetImageIntegrator();
		setZeroVelocity();
		break;
	}

	_setDefaultConstraints();

	if (_phase == VblPhase::LAND_DESCENT && PX4_ISFINITE(v_down)) {
		_constraints.speed_down = math::max(v_down, 0.0f);
	}

	const Vector2f log_error = (_phase == VblPhase::HOLD_REF_ALT_ALIGN) ? align_error : approach_error;

	logStatus(now, gate_ok, xy_aligned, altitude_aligned, fully_aligned,
		  yaw_aligned, heading_valid, heading_age_s, gate_age_s,
		  log_error(0), log_error(1), heading_error_rad, signed_heading_error_rad,
		  v_forward, v_right, v_down, lost_time_s, altitude_agl, altitude_error, landed);

	return true;
}

bool FlightTaskVisionBasedLand::updateTargetIrlock()
{
	irlock_report_s report{};

	if (_irlock_report_sub.update(&report)) {
		// MAVLink LANDING_TARGET with position_valid=false is converted by mavlink_receiver to irlock_report.
		// pos_x/pos_y are tan-angle offsets in camera axes, not pixels. A fresh report means target detected.
		_target_detected = PX4_ISFINITE(report.pos_x) && PX4_ISFINITE(report.pos_y);
		_error_x_px = report.pos_x;
		_error_y_px = report.pos_y;
		_last_target_timestamp_us = report.timestamp;
		return true;
	}

	return false;
}

bool FlightTaskVisionBasedLand::updateTargetHeading()
{
	landing_target_heading_s heading{};

	if (_landing_target_heading_sub.update(&heading)) {
		_target_heading_valid = heading.heading_valid && PX4_ISFINITE(heading.heading_error);
		_target_heading_error_rad = _target_heading_valid ? foldAxisHeadingError(heading.heading_error) : NAN;
		_last_heading_timestamp_us = heading.timestamp;
		return true;
	}

	return false;
}

float FlightTaskVisionBasedLand::getAltitudeAboveGround() const
{
	// Prefer FlightTask's evaluated distance-to-ground. It uses distance sensor height when valid,
	// otherwise home-relative local z, and finally local z altitude.
	if (PX4_ISFINITE(_dist_to_ground)) {
		return _dist_to_ground;
	}

	if (PX4_ISFINITE(_position(2))) {
		return -_position(2);
	}

	return NAN;
}

bool FlightTaskVisionBasedLand::latchLandingPoint()
{
	const vehicle_local_position_s &local_position = _sub_vehicle_local_position.get();

	if (_landing_point_valid) {
		return true;
	}

	if (!local_position.xy_valid
	    || !PX4_ISFINITE(_position(0))
	    || !PX4_ISFINITE(_position(1))
	    || !PX4_ISFINITE(_yaw)) {
		return false;
	}

	_landing_x = _position(0);
	_landing_y = _position(1);
	_landing_yaw = _yaw;
	_landing_point_valid = true;

	return true;
}

bool FlightTaskVisionBasedLand::latchHoldAltitude()
{
	const vehicle_local_position_s &local_position = _sub_vehicle_local_position.get();

	if (_hold_z_valid) {
		return PX4_ISFINITE(_hold_z);
	}

	if (!local_position.z_valid || !PX4_ISFINITE(_position(2))) {
		_hold_z = NAN;
		_hold_z_valid = false;
		return false;
	}

	// VBL_REF_ALT is an AGL decision threshold. The HOLD setpoint uses the current local NED z
	// latched at the transition, avoiding any assumption about home-relative or rangefinder origin.
	_hold_z = _position(2);
	_hold_z_valid = true;

	return true;
}

float FlightTaskVisionBasedLand::calculateLandDescentSpeed() const
{
	// Benchmark the multicopter AUTO LAND descent profile:
	// FlightTaskAuto::_prepareLandSetpoints() interpolates between MPC_Z_VEL_MAX_DN and MPC_LAND_SPEED
	// over MPC_LAND_ALT1/2, then uses MPC_LAND_CRWL below MPC_LAND_ALT3 when range distance is valid.
	const float altitude_agl = getAltitudeAboveGround();

	if (!PX4_ISFINITE(altitude_agl)) {
		return 0.0f;
	}

	float vertical_speed = math::interpolate(altitude_agl,
			       _param_mpc_land_alt2.get(), _param_mpc_land_alt1.get(),
			       _param_mpc_land_speed.get(), _param_mpc_z_vel_max_dn.get());

	if (PX4_ISFINITE(_dist_to_bottom) && _dist_to_bottom <= _param_mpc_land_alt3.get()) {
		vertical_speed = _param_mpc_land_crwl.get();
	}

	return math::max(vertical_speed, 0.0f);
}

bool FlightTaskVisionBasedLand::generateImageAlignmentVelocity(const Vector2f &image_error, float kp, float ki,
		float max_velocity, float dt, Vector2f &velocity_body)
{
	velocity_body.zero();

	if (!PX4_ISFINITE(image_error(0))
	    || !PX4_ISFINITE(image_error(1))
	    || !PX4_ISFINITE(kp)
	    || !PX4_ISFINITE(ki)
	    || !PX4_ISFINITE(max_velocity)) {
		return false;
	}

	kp = math::max(kp, 0.0f);
	ki = math::max(ki, 0.0f);
	max_velocity = math::max(max_velocity, 0.0f);
	_last_image_kp = kp;
	_last_image_ki = ki;
	_last_image_velocity_unclamped_norm = NAN;
	_last_image_velocity_clamped_norm = NAN;
	_last_image_velocity_saturated = false;

	const int sign_x_i = normalizedSign(_param_vbl_sign_x.get());
	const int sign_y_i = normalizedSign(_param_vbl_sign_y.get());

	if (sign_x_i != _last_sign_x || sign_y_i != _last_sign_y) {
		resetImageIntegrator();
		_last_sign_x = sign_x_i;
		_last_sign_y = sign_y_i;
	}

	const float sign_x = static_cast<float>(sign_x_i);
	const float sign_y = static_cast<float>(sign_y_i);

	const Vector2f proportional_body{
		sign_y * kp * image_error(1),
		sign_x * kp * image_error(0)
	};

	Vector2f integral_candidate = _image_error_integral;

	if (PX4_ISFINITE(dt) && dt > 0.0f && dt <= MAX_INTEGRATION_DT_S) {
		integral_candidate += image_error * dt;
	}

	const float integral_velocity_limit = INTEGRAL_VEL_LIMIT_SCALE * max_velocity;

	auto limited_integral = [ki, integral_velocity_limit, sign_x, sign_y](Vector2f integral) {
		if (ki <= FLT_EPSILON || integral_velocity_limit <= FLT_EPSILON) {
			integral.zero();
			return integral;
		}

		Vector2f integral_body{
			sign_y * ki * integral(1),
			sign_x * ki * integral(0)
		};

		if (integral_body.norm() > integral_velocity_limit) {
			integral_body = integral_body.normalized() * integral_velocity_limit;
			integral(0) = sign_x * integral_body(1) / ki;
			integral(1) = sign_y * integral_body(0) / ki;
		}

		return integral;
	};

	integral_candidate = limited_integral(integral_candidate);

	const Vector2f integral_body_candidate{
		sign_y * ki * integral_candidate(1),
		sign_x * ki * integral_candidate(0)
	};

	Vector2f velocity_candidate = proportional_body + integral_body_candidate;

	// Conditional integration: only accept the new integral if the unclamped PI output is not saturated.
	if (max_velocity <= FLT_EPSILON || velocity_candidate.norm() <= max_velocity) {
		_image_error_integral = integral_candidate;
	}

	_image_error_integral = limited_integral(_image_error_integral);

	const Vector2f integral_body{
		sign_y * ki * _image_error_integral(1),
		sign_x * ki * _image_error_integral(0)
	};

	velocity_body = proportional_body + integral_body;
	_last_image_velocity_unclamped_norm = velocity_body.norm();

	if (max_velocity > 0.0f && velocity_body.norm() > max_velocity) {
		velocity_body = velocity_body.normalized() * max_velocity;
	}

	_last_image_velocity_clamped_norm = velocity_body.norm();
	_last_image_velocity_saturated = PX4_ISFINITE(_last_image_velocity_unclamped_norm)
					 && PX4_ISFINITE(_last_image_velocity_clamped_norm)
					 && _last_image_velocity_unclamped_norm > _last_image_velocity_clamped_norm + FLT_EPSILON;

	return PX4_ISFINITE(velocity_body(0)) && PX4_ISFINITE(velocity_body(1));
}

int FlightTaskVisionBasedLand::normalizedSign(int sign_param) const
{
	return sign_param < 0 ? -1 : 1;
}

float FlightTaskVisionBasedLand::foldAxisHeadingError(float heading_error_rad) const
{
	heading_error_rad = matrix::wrap_pi(heading_error_rad);

	if (heading_error_rad > M_PI_2_F) {
		heading_error_rad -= M_PI_F;

	} else if (heading_error_rad < -M_PI_2_F) {
		heading_error_rad += M_PI_F;
	}

	return heading_error_rad;
}

bool FlightTaskVisionBasedLand::applyYawAlignmentSetpoint(float signed_heading_error_rad)
{
	if (!PX4_ISFINITE(_yaw) || !PX4_ISFINITE(signed_heading_error_rad)) {
		return false;
	}

	// LANDING_TARGET orientation carries a current body-relative rectangle axis error. Do not accumulate it
	// on the previous setpoint; compute a fresh local NED yaw setpoint from the current vehicle yaw each update.
	const float yaw_gain = math::constrain(_param_vbl_yaw_gain.get(), 0.0f, 3.0f);
	const float yaw_correction = yaw_gain * signed_heading_error_rad;

	_yaw_setpoint = matrix::wrap_pi(_yaw + yaw_correction);
	_yawspeed_setpoint = 0.0f;

	return PX4_ISFINITE(_yaw_setpoint);
}

void FlightTaskVisionBasedLand::setVelocityBody(float forward_m_s, float right_m_s, float down_m_s)
{
	_position_setpoint.setNaN();
	_acceleration_setpoint.setNaN();
	_jerk_setpoint.setNaN();
	_yawspeed_setpoint = 0.0f;

	if (!PX4_ISFINITE(forward_m_s) || !PX4_ISFINITE(right_m_s) || !PX4_ISFINITE(down_m_s)) {
		setZeroVelocity();
		return;
	}

	if (!PX4_ISFINITE(_yaw)) {
		setZeroVelocity();
		return;
	}

	const float cos_yaw = cosf(_yaw);
	const float sin_yaw = sinf(_yaw);

	const float max_xy_velocity = math::max(_param_mpc_xy_vel_max.get(), 0.0f);

	// PX4 firmware setpoints are local NED, while this task commands body FRD velocity:
	// body FRD x=forward(+), y=right(+), z=down(+). _yaw is the PX4 local NED heading.
	// Do not use the MAVROS/ROS ENU conversion from the Python phase2.py script here.
	Vector2f velocity_xy{
		cos_yaw * forward_m_s - sin_yaw * right_m_s,
		sin_yaw * forward_m_s + cos_yaw * right_m_s
	};

	if (PX4_ISFINITE(max_xy_velocity) && max_xy_velocity > 0.0f && velocity_xy.norm() > max_xy_velocity) {
		velocity_xy = velocity_xy.normalized() * max_xy_velocity;
	}

	_velocity_setpoint(0) = velocity_xy(0);
	_velocity_setpoint(1) = velocity_xy(1);
	_velocity_setpoint(2) = down_m_s;
	_yaw_setpoint = _yaw;
}

bool FlightTaskVisionBasedLand::setHoldAltitudeVelocityBody(float forward_m_s, float right_m_s)
{
	_position_setpoint.setNaN();
	_velocity_setpoint.setNaN();
	_acceleration_setpoint.setNaN();
	_jerk_setpoint.setNaN();
	_yawspeed_setpoint = 0.0f;

	if (!_hold_z_valid
	    || !PX4_ISFINITE(_hold_z)
	    || !PX4_ISFINITE(forward_m_s)
	    || !PX4_ISFINITE(right_m_s)
	    || !PX4_ISFINITE(_yaw)) {
		setZeroVelocity();
		return false;
	}

	const float cos_yaw = cosf(_yaw);
	const float sin_yaw = sinf(_yaw);

	// HOLD_REF_ALT_ALIGN mixes horizontal velocity control with vertical position hold:
	// XY velocity is local NED feedforward, while Z position is the one-shot local NED z
	// latched at HOLD entry. Do not refresh _hold_z with the current z each cycle.
	Vector2f velocity_xy{
		cos_yaw * forward_m_s - sin_yaw * right_m_s,
		sin_yaw * forward_m_s + cos_yaw * right_m_s
	};

	const float max_xy_velocity = math::max(_param_mpc_xy_vel_max.get(), 0.0f);

	if (PX4_ISFINITE(max_xy_velocity) && max_xy_velocity > 0.0f && velocity_xy.norm() > max_xy_velocity) {
		velocity_xy = velocity_xy.normalized() * max_xy_velocity;
	}

	_position_setpoint(0) = NAN;
	_position_setpoint(1) = NAN;
	_position_setpoint(2) = _hold_z;
	_velocity_setpoint(0) = velocity_xy(0);
	_velocity_setpoint(1) = velocity_xy(1);
	_velocity_setpoint(2) = NAN;
	_yaw_setpoint = _yaw;

	return PX4_ISFINITE(_position_setpoint(2))
	       && PX4_ISFINITE(_velocity_setpoint(0))
	       && PX4_ISFINITE(_velocity_setpoint(1));
}

void FlightTaskVisionBasedLand::setLandingDescentSetpoint(float down_m_s)
{
	_position_setpoint.setNaN();
	_velocity_setpoint.setNaN();
	_acceleration_setpoint.setNaN();
	_jerk_setpoint.setNaN();
	_yawspeed_setpoint = 0.0f;

	if (!_landing_point_valid
	    || !PX4_ISFINITE(_landing_x)
	    || !PX4_ISFINITE(_landing_y)
	    || !PX4_ISFINITE(_landing_yaw)
	    || !PX4_ISFINITE(down_m_s)) {
		setZeroVelocity();
		return;
	}

	// Hold the local NED X/Y position latched at alignment completion and descend with LAND-style velocity.
	// Z position remains uncontrolled; positive velocity_setpoint(2) is down in PX4 local NED.
	_position_setpoint(0) = _landing_x;
	_position_setpoint(1) = _landing_y;
	_position_setpoint(2) = NAN;
	_velocity_setpoint(0) = 0.0f;
	_velocity_setpoint(1) = 0.0f;
	_velocity_setpoint(2) = down_m_s;
	_yaw_setpoint = _landing_yaw;
	_constraints.speed_down = math::max(down_m_s, 0.0f);
}

void FlightTaskVisionBasedLand::setZeroVelocity()
{
	_position_setpoint.setNaN();
	_velocity_setpoint.zero();
	_acceleration_setpoint.setNaN();
	_jerk_setpoint.setNaN();
	_yaw_setpoint = PX4_ISFINITE(_yaw) ? _yaw : 0.0f;
	_yawspeed_setpoint = 0.0f;
}

void FlightTaskVisionBasedLand::resetImageIntegrator()
{
	_image_error_integral.zero();
}

void FlightTaskVisionBasedLand::resetGateTimer()
{
	_gate_enter_time_us = 0;
}

void FlightTaskVisionBasedLand::resetHoldAltitude()
{
	_hold_z_valid = false;
	_hold_z = NAN;
}

void FlightTaskVisionBasedLand::resetTouchdownTimer()
{
	_touchdown_enter_time_us = 0;
}

void FlightTaskVisionBasedLand::clampBodyXYVelocity(float &v_forward, float &v_right) const
{
	const float max_xy_velocity = PX4_ISFINITE(_param_vbl_max_xy_vel.get()) ?
				      math::max(_param_vbl_max_xy_vel.get(), 0.0f) : 0.0f;

	clampBodyXYVelocity(v_forward, v_right, max_xy_velocity);
}

void FlightTaskVisionBasedLand::clampBodyXYVelocity(float &v_forward, float &v_right, float max_xy_velocity) const
{
	Vector2f velocity_body_xy{v_forward, v_right};

	if (max_xy_velocity > 0.0f && velocity_body_xy.norm() > max_xy_velocity) {
		velocity_body_xy = velocity_body_xy.normalized() * max_xy_velocity;
		v_forward = velocity_body_xy(0);
		v_right = velocity_body_xy(1);
	}
}

const char *FlightTaskVisionBasedLand::phaseName(VblPhase phase) const
{
	switch (phase) {
	case VblPhase::WAIT_TARGET:
		return "WAIT";

	case VblPhase::APPROACH_ALIGN:
		return "APP";

	case VblPhase::HOLD_REF_ALT_ALIGN:
		return "HOLD";

	case VblPhase::LAND_DESCENT:
		return "LAND";

	case VblPhase::TOUCHDOWN:
		return "TD";

	case VblPhase::FINISHED:
		return "FIN";

	case VblPhase::ABORT:
		return "ABORT";
	}

	return "UNKNOWN";
}

void FlightTaskVisionBasedLand::logStatus(hrt_abstime now, bool gate_ok, bool xy_aligned, bool altitude_aligned,
		bool fully_aligned, bool yaw_aligned, bool heading_valid, float heading_age_s, float gate_age_s,
		float corrected_error_x, float corrected_error_y, float heading_error_rad, float signed_heading_error_rad,
		float v_forward, float v_right, float v_down, float lost_time_s, float altitude_agl, float altitude_error,
		bool landed) const
{
	(void)lost_time_s;

	static hrt_abstime last_log_us{0};

	if (now - last_log_us <= 1_s) {
		return;
	}

	const float yaw_gain = math::constrain(_param_vbl_yaw_gain.get(), 0.0f, 3.0f);
	const float yaw_correction_rad = PX4_ISFINITE(signed_heading_error_rad) ? yaw_gain * signed_heading_error_rad : NAN;

	PX4_INFO("VBL ph=%s alt=%.2f ref=%.2f ae=%.2f hz=%.2f z=%.2f aa=%d ix=%.3f iy=%.3f cx=%.3f cy=%.3f xy=%d hv=%d ha=%.1f he=%.1f she=%.1f yg=%.2f yc=%.1f ya=%d full=%d ht=%.1f latch=%d kp=%.3f ki=%.3f xyu=%.2f xyc=%.2f sat=%d vf=%.2f vr=%.2f vd=%.2f sp=(%.2f %.2f %.2f) gate=%d landed=%d",
		 phaseName(_phase),
		 (double)altitude_agl,
		 (double)_param_vbl_ref_alt.get(),
		 (double)altitude_error,
		 (double)_hold_z,
		 (double)_position(2),
		 altitude_aligned,
		 (double)_error_x_px,
		 (double)_error_y_px,
		 (double)corrected_error_x,
		 (double)corrected_error_y,
		 xy_aligned,
		 heading_valid,
		 (double)heading_age_s,
		 (double)math::degrees(heading_error_rad),
		 (double)math::degrees(signed_heading_error_rad),
		 (double)yaw_gain,
		 (double)math::degrees(yaw_correction_rad),
		 yaw_aligned,
		 fully_aligned,
		 (double)gate_age_s,
		 _landing_point_valid,
		 (double)_last_image_kp,
		 (double)_last_image_ki,
		 (double)_last_image_velocity_unclamped_norm,
		 (double)_last_image_velocity_clamped_norm,
		 _last_image_velocity_saturated,
		 (double)v_forward,
		 (double)v_right,
		 (double)v_down,
		 (double)_velocity_setpoint(0),
		 (double)_velocity_setpoint(1),
		 (double)_velocity_setpoint(2),
		 gate_ok,
		 landed);

	last_log_us = now;
}
