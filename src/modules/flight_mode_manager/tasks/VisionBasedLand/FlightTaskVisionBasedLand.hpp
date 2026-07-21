#pragma once

#include "FlightTask.hpp"

#include <drivers/drv_hrt.h>
#include <math.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/irlock_report.h>
#include <uORB/topics/landing_target_heading.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_status.h>

enum class VblPhase {
    WAIT_TARGET,
    APPROACH_ALIGN,
    HOLD_REF_ALT_ALIGN,
    LAND_DESCENT,
    TOUCHDOWN,
    FINISHED,
    ABORT
};

class FlightTaskVisionBasedLand : public FlightTask
{
public:
    FlightTaskVisionBasedLand() = default;
    ~FlightTaskVisionBasedLand() override = default;

    bool activate(const trajectory_setpoint_s &last_setpoint) override;
    bool update() override;

private:
    bool updateTargetIrlock();
    bool updateTargetHeading();
    float getAltitudeAboveGround() const;
    bool latchLandingPoint();
    bool latchHoldAltitude();
    float calculateLandDescentSpeed() const;
    bool generateImageAlignmentVelocity(const matrix::Vector2f &image_error, float kp, float ki,
                                        float max_velocity, float dt, matrix::Vector2f &velocity_body);
    int normalizedSign(int sign_param) const;
    float foldAxisHeadingError(float heading_error_rad) const;
    bool applyYawAlignmentSetpoint(float signed_heading_error_rad);
    void setVelocityBody(float forward_m_s, float right_m_s, float down_m_s);
    bool setHoldAltitudeVelocityBody(float forward_m_s, float right_m_s);
    void setLandingDescentSetpoint(float down_m_s);
    void setZeroVelocity();
    void resetImageIntegrator();
    void resetGateTimer();
    void resetHoldAltitude();
    void resetTouchdownTimer();
    const char *phaseName(VblPhase phase) const;
    void clampBodyXYVelocity(float &v_forward, float &v_right) const;
    void clampBodyXYVelocity(float &v_forward, float &v_right, float max_xy_velocity) const;
    void logStatus(hrt_abstime now, bool gate_ok, bool xy_aligned, bool altitude_aligned, bool fully_aligned,
                   bool yaw_aligned, bool heading_valid, float heading_age_s, float gate_age_s,
                   float corrected_error_x, float corrected_error_y, float heading_error_rad,
                   float signed_heading_error_rad, float v_forward, float v_right, float v_down,
                   float lost_time_s, float altitude_agl, float altitude_error, bool landed) const;

    uORB::Subscription _irlock_report_sub{ORB_ID(irlock_report)};
    uORB::Subscription _landing_target_heading_sub{ORB_ID(landing_target_heading)};
    uORB::SubscriptionData<vehicle_land_detected_s> _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
    uORB::SubscriptionData<vehicle_status_s> _vehicle_status_sub{ORB_ID(vehicle_status)};

    VblPhase _phase{VblPhase::WAIT_TARGET};
    bool _vertical_descent_latched{false};
    hrt_abstime _gate_enter_time_us{0};
    hrt_abstime _touchdown_enter_time_us{0};

    bool _target_detected{false};
    bool _target_stale{true};
    // These fields currently store irlock_report pos_x/pos_y tan-angle offsets, not raw pixels.
    float _error_x_px{NAN};
    float _error_y_px{NAN};
    hrt_abstime _last_target_timestamp_us{0};
    hrt_abstime _target_lost_start_us{0};
    matrix::Vector2f _image_error_integral{};
    int _last_sign_x{0};
    int _last_sign_y{0};

    bool _target_heading_valid{false};
    float _target_heading_error_rad{NAN};
    hrt_abstime _last_heading_timestamp_us{0};

    bool _landing_point_valid{false};
    float _landing_x{NAN};
    float _landing_y{NAN};
    float _landing_yaw{NAN};
    bool _hold_z_valid{false};
    float _hold_z{NAN};

    float _last_image_kp{NAN};
    float _last_image_ki{NAN};
    float _last_image_velocity_unclamped_norm{NAN};
    float _last_image_velocity_clamped_norm{NAN};
    bool _last_image_velocity_saturated{false};

    DEFINE_PARAMETERS_CUSTOM_PARENT(FlightTask,
                    (ParamFloat<px4::params::VBL_REF_ALT>) _param_vbl_ref_alt,
                    (ParamFloat<px4::params::VBL_REF_X>) _param_vbl_ref_x,
                    (ParamFloat<px4::params::VBL_REF_Y>) _param_vbl_ref_y,
                    (ParamFloat<px4::params::VBL_XY_GAIN>) _param_vbl_xy_gain,
                    (ParamFloat<px4::params::VBL_APP_SCALE>) _param_vbl_app_scale,
                    (ParamFloat<px4::params::VBL_MAX_XY_VEL>) _param_vbl_max_xy_vel,
                    (ParamFloat<px4::params::VBL_ALIGN_GATE>) _param_vbl_align_gate,
                    (ParamInt<px4::params::VBL_SIGN_X>) _param_vbl_sign_x,
                    (ParamInt<px4::params::VBL_SIGN_Y>) _param_vbl_sign_y,
                    (ParamFloat<px4::params::VBL_YAW_GATE>) _param_vbl_yaw_gate,
                    (ParamFloat<px4::params::VBL_YAW_GAIN>) _param_vbl_yaw_gain,
                    (ParamInt<px4::params::VBL_YAW_SIGN>) _param_vbl_yaw_sign,
                    (ParamFloat<px4::params::MPC_LAND_ALT1>) _param_mpc_land_alt1,
                    (ParamFloat<px4::params::MPC_LAND_ALT2>) _param_mpc_land_alt2,
                    (ParamFloat<px4::params::MPC_LAND_ALT3>) _param_mpc_land_alt3,
                    (ParamFloat<px4::params::MPC_LAND_CRWL>) _param_mpc_land_crwl,
                    (ParamFloat<px4::params::MPC_LAND_SPEED>) _param_mpc_land_speed
                   )
};
