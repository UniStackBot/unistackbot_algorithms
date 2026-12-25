#include "unistackbot_chassis_plugins/swerve_trajectory_planner.hpp"

#include <algorithm>

namespace unistackbot_chassis_plugins
{
namespace
{
constexpr double kZeroSpeed = 1e-5;
constexpr double kZeroAcceleration = 1e-4;

void capNorm(double & x, double & y, double limit)
{
	const double norm = std::hypot(x, y);
	if (norm > limit)
	{
		x *= limit / norm;
		y *= limit / norm;
	}
}

double goalAcceleration(double error, double limit, double jerk)
{
	const double distance = std::abs(error);
	const double cap = std::min({limit, 12.0 * distance, std::sqrt(jerk * distance)});
	return std::copysign(cap, error);
}
} // namespace

void SwerveTrajectoryPlanner::configure(PlannerConfig config) noexcept
{
	config_ = config;
	reset();
}

void SwerveTrajectoryPlanner::reset() noexcept
{
	velocity_ = {};
	acceleration_ = {};
	last_motion_ = MotionKind::kForward;
}

MotionKind SwerveTrajectoryPlanner::classify(Twist target) noexcept
{
	const double linear = std::hypot(target.vx, target.vy);
	if (std::abs(target.wz) > kZeroSpeed)
	{
		if (linear < kZeroSpeed)
		{
			return MotionKind::kRotate;
		}
		return std::abs(target.wz) * 0.4 > linear ? MotionKind::kRotationArc : MotionKind::kTranslationArc;
	}
	if (std::abs(target.vx) > kZeroSpeed && std::abs(target.vy) > kZeroSpeed)
	{
		return MotionKind::kDiagonal;
	}
	if (std::abs(target.vy) > kZeroSpeed)
	{
		return target.vy > 0.0 ? MotionKind::kLeft : MotionKind::kRight;
	}
	return target.vx < 0.0 ? MotionKind::kReverse : MotionKind::kForward;
}

Twist SwerveTrajectoryPlanner::update(Twist target, double dt) noexcept
{
	const bool target_zero = std::hypot(target.vx, target.vy) < kZeroSpeed && std::abs(target.wz) < kZeroSpeed;
	if (!target_zero)
	{
		last_motion_ = classify(target);
	}
	const auto & directional = config_.modes[static_cast<std::size_t>(last_motion_)];
	capNorm(target.vx, target.vy, directional.speed_scale * config_.max_linear_speed);
	const double angular_limit = directional.speed_scale * config_.max_angular_speed;
	target.wz = std::clamp(target.wz, -angular_limit, angular_limit);

	const Twist error{target.vx - velocity_.vx, target.vy - velocity_.vy, target.wz - velocity_.wz};
	const bool linear_braking = velocity_.vx * error.vx + velocity_.vy * error.vy < 0.0;
	const bool angular_braking = velocity_.wz * error.wz < 0.0;
	const double linear_acc = linear_braking ? config_.linear_deceleration * directional.deceleration_scale : config_.linear_acceleration * directional.acceleration_scale;
	const double angular_acc = angular_braking ? config_.angular_deceleration * directional.deceleration_scale : config_.angular_acceleration * directional.acceleration_scale;
	double aim_x = goalAcceleration(error.vx, linear_acc, config_.linear_jerk);
	double aim_y = goalAcceleration(error.vy, linear_acc, config_.linear_jerk);
	capNorm(aim_x, aim_y, linear_acc);
	double delta_x = aim_x - acceleration_.vx;
	double delta_y = aim_y - acceleration_.vy;
	capNorm(delta_x, delta_y, config_.linear_jerk * dt);
	const double angular_jerk_step = config_.angular_jerk * dt;
	const double delta_yaw = std::clamp(goalAcceleration(error.wz, angular_acc, config_.angular_jerk) - acceleration_.wz, -angular_jerk_step, angular_jerk_step);

	velocity_.vx += (acceleration_.vx + 0.5 * delta_x) * dt;
	velocity_.vy += (acceleration_.vy + 0.5 * delta_y) * dt;
	velocity_.wz += (acceleration_.wz + 0.5 * delta_yaw) * dt;
	acceleration_.vx += delta_x;
	acceleration_.vy += delta_y;
	acceleration_.wz += delta_yaw;
	capNorm(velocity_.vx, velocity_.vy, config_.max_linear_speed);
	velocity_.wz = std::clamp(velocity_.wz, -config_.max_angular_speed, config_.max_angular_speed);
	if (target_zero && stopped())
	{
		reset();
	}
	return velocity_;
}

bool SwerveTrajectoryPlanner::stopped() const noexcept
{
	return std::hypot(velocity_.vx, velocity_.vy) < kZeroSpeed && std::abs(velocity_.wz) < kZeroSpeed && std::hypot(acceleration_.vx, acceleration_.vy) < kZeroAcceleration &&
		std::abs(acceleration_.wz) < kZeroAcceleration;
}

} // namespace unistackbot_chassis_plugins
