#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace unistackbot_chassis_plugins
{

struct Twist
{
	double vx = 0.0;
	double vy = 0.0;
	double wz = 0.0;
};

[[nodiscard]] inline bool isFinite(Twist twist)
{
	return std::isfinite(twist.vx) && std::isfinite(twist.vy) && std::isfinite(twist.wz);
}

struct WheelConfig
{
	std::string steer_joint;
	std::string wheel_joint;
	double x_m = 0.0;
	double y_m = 0.0;
	double min_steer_rad = -3.14;
	double max_steer_rad = 3.14;
	double steer_offset_rad = 0.0; // Joint angle that aligns the wheel with the forward axis.
	double steer_direction = 1.0;
	double drive_direction = 1.0;
	double anti_slip_angle_rad = 0.0;
};

struct WheelState
{
	double steer_rad = 0.0;
	double drive_rad_s = 0.0;
	bool drive_valid = false;
};

struct WheelCommand
{
	double steer_rad = 0.0;
	double drive_rad_s = 0.0;
};

enum class MotionRegime
{
	kTranslationDominant,
	kRotationDominant,
	kPureRotation,
};

enum class MotionKind : std::size_t
{
	kForward,
	kReverse,
	kLeft,
	kRight,
	kRotate,
	kDiagonal,
	kTranslationArc,
	kRotationArc,
	kCount,
};

struct MotionLimits
{
	double speed_scale = 1.0;
	double acceleration_scale = 1.0;
	double deceleration_scale = 1.0;
};

struct PlannerConfig
{
	double max_linear_speed = 0.8;
	double max_angular_speed = 1.2;
	double linear_acceleration = 1.4;
	double angular_acceleration = 2.5;
	double linear_deceleration = 1.8;
	double angular_deceleration = 3.0;
	double linear_jerk = 12.0;
	double angular_jerk = 22.0;
	std::array<MotionLimits, static_cast<std::size_t>(MotionKind::kCount)> modes{};
};

struct SwerveConfig
{
	std::vector<WheelConfig> wheels;
	PlannerConfig planner;
	double wheel_radius_m = 0.0765;
	double max_drive_velocity_rad_s = 30.0;
	double max_steer_velocity_rad_s = 6.0;
	double prepare_error_rad = 0.12;
	double reorient_error_rad = 0.9;
	double branch_hysteresis_rad = 0.12;
	double near_icr_speed_m_s = 0.015;
	unsigned regime_confirm_cycles = 3;
	unsigned wheel_direction_mode = 1;
	bool simultaneous_drive = false;
	bool anti_slip_on_idle = false;
};

struct TwistEstimate
{
	Twist twist{};
	unsigned observable_rank = 0;
	double rms_error = 0.0;
	double condition_number = 0.0;
};

[[nodiscard]] bool validConfig(const SwerveConfig & config);

} // namespace unistackbot_chassis_plugins
