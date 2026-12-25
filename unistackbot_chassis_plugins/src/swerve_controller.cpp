#include "unistackbot_chassis_plugins/swerve_controller.hpp"

#include <algorithm>

namespace unistackbot_chassis_plugins
{
namespace
{
constexpr double kMotionEpsilon = 1e-5;
constexpr double kMaxControlStep = 0.1;

bool positive(double value)
{
	return std::isfinite(value) && value > 0.0;
}

bool signedAxis(double value)
{
	return value == -1.0 || value == 1.0;
}
} // namespace

bool validConfig(const SwerveConfig & config)
{
	const auto & planner = config.planner;
	if (config.wheels.size() < 2 || !positive(config.wheel_radius_m) || !positive(config.max_drive_velocity_rad_s) || !positive(config.max_steer_velocity_rad_s) ||
		!positive(config.prepare_error_rad) || config.reorient_error_rad < config.prepare_error_rad || !std::isfinite(config.reorient_error_rad) || !std::isfinite(config.branch_hysteresis_rad) ||
		config.branch_hysteresis_rad < 0.0 || !positive(config.near_icr_speed_m_s) || !config.regime_confirm_cycles || config.wheel_direction_mode > 1 || !positive(planner.max_linear_speed) ||
		!positive(planner.max_angular_speed) || !positive(planner.linear_acceleration) || !positive(planner.angular_acceleration) || !positive(planner.linear_deceleration) ||
		!positive(planner.angular_deceleration) || !positive(planner.linear_jerk) || !positive(planner.angular_jerk))
	{
		return false;
	}
	for (const auto & limits : planner.modes)
	{
		if (!positive(limits.speed_scale) || limits.speed_scale > 1.0 || !positive(limits.acceleration_scale) || limits.acceleration_scale > 1.0 || !positive(limits.deceleration_scale) ||
			limits.deceleration_scale > 1.0)
		{
			return false;
		}
	}
	for (const auto & wheel : config.wheels)
	{
		const double max_speed = planner.max_linear_speed + planner.max_angular_speed * std::hypot(wheel.x_m, wheel.y_m);
		if (!std::isfinite(max_speed / config.wheel_radius_m) || !std::isfinite(wheel.min_steer_rad) || !std::isfinite(wheel.max_steer_rad) || !std::isfinite(wheel.steer_offset_rad) ||
			wheel.min_steer_rad >= wheel.max_steer_rad || !signedAxis(wheel.steer_direction) || !signedAxis(wheel.drive_direction) || !std::isfinite(wheel.anti_slip_angle_rad) ||
			wheel.anti_slip_angle_rad < wheel.min_steer_rad || wheel.anti_slip_angle_rad > wheel.max_steer_rad)
		{
			return false;
		}
	}
	return true;
}

bool SwerveController::configure(const SwerveConfig & config)
{
	if (!validConfig(config))
	{
		return false;
	}
	config_ = config;
	kinematics_.configure(config_);
	planner_.configure(config_.planner);
	targets_.assign(config_.wheels.size(), {});
	output_.assign(config_.wheels.size(), {});
	locked_angles_.assign(config_.wheels.size(), 0.0);
	projection_locked_ = false;
	state_.reset();
	filter_.reset();
	return true;
}

void SwerveController::reset(const std::vector<WheelState> & measured) noexcept
{
	planner_.reset();
	kinematics_.reset();
	state_.reset();
	filter_.reset();
	projection_locked_ = false;
	for (std::size_t index = 0; index < output_.size(); ++index)
	{
		const auto & wheel = config_.wheels[index];
		output_[index] = {std::clamp(measured[index].steer_rad, wheel.min_steer_rad, wheel.max_steer_rad), 0.0};
	}
}

void SwerveController::stop() noexcept
{
	state_.stop();
}

void SwerveController::fault() noexcept
{
	state_.fault();
	planner_.reset();
	for (auto & command : output_)
	{
		command.drive_rad_s = 0.0;
	}
}

void SwerveController::update(Twist demand, const std::vector<WheelState> & measured, double dt) noexcept
{
	if (!isFinite(demand) || !positive(dt) || dt > kMaxControlStep || measured.size() != output_.size())
	{
		fault();
		return;
	}
	for (const auto & sample : measured)
	{
		if (!std::isfinite(sample.steer_rad))
		{
			fault();
			return;
		}
	}
	const auto old_state = state_.state();
	if (old_state == SwerveState::kFault)
	{
		return;
	}
	// Bound the input before computing the velocity field. Preserve planar direction when limiting both components.
	const double largest_component = std::max(std::abs(demand.vx), std::abs(demand.vy));
	if (largest_component > config_.planner.max_linear_speed)
	{
		const double scale = config_.planner.max_linear_speed / largest_component;
		demand.vx *= scale;
		demand.vy *= scale;
	}
	demand.wz = std::clamp(demand.wz, -config_.planner.max_angular_speed, config_.planner.max_angular_speed);
	const bool requested = std::hypot(demand.vx, demand.vy) > kMotionEpsilon || std::abs(demand.wz) > kMotionEpsilon;
	const double angular_error = kinematics_.steeringError(demand, measured);
	const bool aligned = config_.simultaneous_drive || angular_error <= config_.prepare_error_rad;
	const bool reorient = angular_error > config_.reorient_error_rad;
	const auto state = state_.update(requested, planner_.stopped(), reorient, aligned, config_.anti_slip_on_idle);
	const bool decelerating = state == SwerveState::kDecelerating || state == SwerveState::kSoftEstop;
	const Twist planned = planner_.update(state == SwerveState::kRunning ? demand : Twist{}, dt);
	if (decelerating && (!projection_locked_ || old_state != state))
	{
		for (std::size_t index = 0; index < measured.size(); ++index)
		{
			const auto & wheel = config_.wheels[index];
			locked_angles_[index] = std::clamp(measured[index].steer_rad, wheel.min_steer_rad, wheel.max_steer_rad);
		}
	}
	projection_locked_ = decelerating;
	if (state == SwerveState::kRunning || state == SwerveState::kSteerPrepare)
	{
		kinematics_.solve(demand, measured, targets_);
	}
	const double max_delta = config_.max_steer_velocity_rad_s * dt;
	double peak = config_.max_drive_velocity_rad_s;
	for (std::size_t index = 0; index < output_.size(); ++index)
	{
		auto & command = output_[index];
		const auto & target = targets_[index];
		double angle = command.steer_rad;
		double drive = 0.0;

		if (decelerating)
		{
			angle = locked_angles_[index];
			drive = kinematics_.project(planned, index, angle);
		}
		else if (state == SwerveState::kAntiSlip)
		{
			angle = config_.wheels[index].anti_slip_angle_rad;
		}
		else if (state == SwerveState::kRunning || state == SwerveState::kSteerPrepare)
		{
			angle = target.steer_rad;
			if (state == SwerveState::kRunning && std::abs(target.drive_rad_s) > 0.0)
			{
				// Project the planned twist along the measured rolling direction while the steering servo converges.
				drive = kinematics_.project(planned, index, measured[index].steer_rad);
			}
		}
		command.steer_rad += std::clamp(angle - command.steer_rad, -max_delta, max_delta);
		command.drive_rad_s = drive;
		peak = std::max(peak, std::abs(drive));
	}
	const double scale = config_.max_drive_velocity_rad_s / peak;
	for (auto & command : output_)
	{
		command.drive_rad_s *= scale;
	}
}

} // namespace unistackbot_chassis_plugins
