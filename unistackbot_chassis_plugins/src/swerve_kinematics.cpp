#include "unistackbot_chassis_plugins/swerve_kinematics.hpp"

#include <algorithm>
#include <limits>

#include <Eigen/SVD>

namespace unistackbot_chassis_plugins
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kFullTurn = 2 * kPi;
constexpr double kMotionEpsilon = 1e-6;

double normAt(Twist twist, const WheelConfig & wheel)
{
	return std::hypot(twist.vx - twist.wz * wheel.y_m, twist.vy + twist.wz * wheel.x_m);
}

// Select a winding inside the physical hard stops, expanding the search by a full turn if needed.
double withinStops(double angle, double measured, const WheelConfig & wheel)
{
	const double first_turn = std::ceil((wheel.min_steer_rad - angle) / kFullTurn);
	const double last_turn = std::floor((wheel.max_steer_rad - angle) / kFullTurn);
	if (first_turn > last_turn)
	{
		const double low_error = std::abs(std::remainder(angle - wheel.min_steer_rad, kFullTurn));
		const double high_error = std::abs(std::remainder(angle - wheel.max_steer_rad, kFullTurn));
		return low_error <= high_error ? wheel.min_steer_rad : wheel.max_steer_rad;
	}
	const double turns = std::clamp(std::round((measured - angle) / kFullTurn), first_turn, last_turn);
	return std::clamp(angle + turns * kFullTurn, wheel.min_steer_rad, wheel.max_steer_rad);
}
} // namespace

void SwerveKinematics::configure(const SwerveConfig & config)
{
	config_ = config;
	memory_.assign(config_.wheels.size(), {});
	chassis_radius_ = 0.0;
	for (const auto & wheel : config_.wheels)
	{
		chassis_radius_ = std::max(chassis_radius_, std::hypot(wheel.x_m, wheel.y_m));
	}
	reset();
}

void SwerveKinematics::reset() noexcept
{
	std::fill(memory_.begin(), memory_.end(), WheelMemory{});
	regime_ = candidate_ = MotionRegime::kTranslationDominant;
	confirm_cycles_ = 0;
}

void SwerveKinematics::updateRegime(Twist twist) noexcept
{
	if (!config_.wheel_direction_mode)
	{
		return;
	}
	const double translation = std::hypot(twist.vx, twist.vy);
	const double rotation = std::abs(twist.wz) * chassis_radius_;
	if (translation + rotation < kMotionEpsilon)
	{
		confirm_cycles_ = 0;
		return;
	}
	MotionRegime desired = regime_;
	const double pure_threshold = config_.near_icr_speed_m_s * (regime_ == MotionRegime::kPureRotation ? 2.0 : 1.0);
	if (translation < pure_threshold && rotation >= config_.near_icr_speed_m_s)
	{
		desired = MotionRegime::kPureRotation;
	}
	else if (rotation > translation * 1.2)
	{
		desired = MotionRegime::kRotationDominant;
	}
	else if (rotation < translation * 0.8 || regime_ == MotionRegime::kPureRotation)
	{
		desired = MotionRegime::kTranslationDominant;
	}

	if (candidate_ != desired || desired == regime_)
	{
		candidate_ = desired;
		confirm_cycles_ = 0;
	}
	if (desired != regime_ && ++confirm_cycles_ >= config_.regime_confirm_cycles)
	{
		regime_ = desired;
		confirm_cycles_ = 0;
	}
}

double SwerveKinematics::selectAngle(Twist twist, std::size_t index, double measured) const noexcept
{
	const auto & wheel = config_.wheels[index];
	const auto & memory = memory_[index];
	const double x = twist.vx - twist.wz * wheel.y_m;
	const double y = twist.vy + twist.wz * wheel.x_m;
	if (std::hypot(x, y) < kMotionEpsilon)
	{
		return std::clamp(measured, wheel.min_steer_rad, wheel.max_steer_rad);
	}
	const double heading = std::atan2(y, x);
	const double forward = withinStops(wheel.steer_offset_rad + wheel.steer_direction * heading, measured, wheel);
	const double reverse = withinStops(wheel.steer_offset_rad + wheel.steer_direction * (heading + kPi), measured, wheel);

	const auto cost = [&](double angle)
	{
		const double actual = wheel.steer_direction * (angle - wheel.steer_offset_rad);
		// Penalize candidates clipped by joint stops that cannot align with the rolling direction.
		const double alignment_error = std::abs(std::remainder(actual - heading, kPi));
		double cost = std::abs(angle - measured) + 2.0 * alignment_error;
		if (config_.wheel_direction_mode && memory.initialized && std::abs(angle - memory.angle) > kPi / 2)
		{
			const double bias = regime_ == MotionRegime::kTranslationDominant ? 1.0 : 1.5;
			cost += bias * config_.branch_hysteresis_rad;
		}
		return cost;
	};
	return cost(forward) <= cost(reverse) ? forward : reverse;
}

void SwerveKinematics::solve(Twist twist, const std::vector<WheelState> & measured, std::vector<WheelCommand> & output) noexcept
{
	updateRegime(twist);
	double peak = config_.max_drive_velocity_rad_s;
	for (std::size_t index = 0; index < config_.wheels.size(); ++index)
	{
		auto & memory = memory_[index];
		const double speed = normAt(twist, config_.wheels[index]);
		if (!memory.initialized)
		{
			memory.angle = measured[index].steer_rad;
			memory.initialized = true;
		}
		if (config_.wheel_direction_mode && speed < config_.near_icr_speed_m_s)
		{
			memory.frozen = true;
			memory.release_cycles = 0;
		}
		if (memory.frozen && speed >= 2.0 * config_.near_icr_speed_m_s)
		{
			if (++memory.release_cycles >= config_.regime_confirm_cycles)
			{
				memory.frozen = false;
				memory.release_cycles = 0;
			}
		}
		else if (memory.frozen)
		{
			memory.release_cycles = 0;
		}
		if (!memory.frozen && speed > kMotionEpsilon)
		{
			memory.angle = selectAngle(twist, index, measured[index].steer_rad);
		}
		output[index] = {memory.angle, memory.frozen ? 0.0 : project(twist, index, memory.angle)};
		peak = std::max(peak, std::abs(output[index].drive_rad_s));
	}
	const double scale = config_.max_drive_velocity_rad_s / peak;
	for (auto & wheel : output)
	{
		wheel.drive_rad_s *= scale;
	}
}

double SwerveKinematics::steeringError(Twist twist, const std::vector<WheelState> & measured) const noexcept
{
	double error = 0.0;
	for (std::size_t index = 0; index < config_.wheels.size(); ++index)
	{
		if (normAt(twist, config_.wheels[index]) >= config_.near_icr_speed_m_s)
		{
			error = std::max(error, std::abs(selectAngle(twist, index, measured[index].steer_rad) - measured[index].steer_rad));
		}
	}
	return error;
}

double SwerveKinematics::project(Twist twist, std::size_t index, double steer_rad) const noexcept
{
	const auto & wheel = config_.wheels[index];
	const double angle = wheel.steer_direction * (steer_rad - wheel.steer_offset_rad);
	const double vx = twist.vx - twist.wz * wheel.y_m;
	const double vy = twist.vy + twist.wz * wheel.x_m;
	return wheel.drive_direction * (std::cos(angle) * vx + std::sin(angle) * vy) / config_.wheel_radius_m;
}

TwistEstimate SwerveKinematics::estimateTwist(const std::vector<WheelState> & measured) const noexcept
{
	Eigen::Matrix3d normal = Eigen::Matrix3d::Zero();
	Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
	double sum_squared = 0.0;
	unsigned valid_count = 0;
	for (std::size_t index = 0; index < config_.wheels.size(); ++index)
	{
		const auto & sample = measured[index];
		if (!sample.drive_valid || !std::isfinite(sample.steer_rad) || !std::isfinite(sample.drive_rad_s))
		{
			continue;
		}
		const auto & wheel = config_.wheels[index];
		const double angle = wheel.steer_direction * (sample.steer_rad - wheel.steer_offset_rad);
		const double speed = wheel.drive_direction * sample.drive_rad_s * config_.wheel_radius_m;
		const Eigen::Matrix<double, 2, 3> rows{{1.0, 0.0, -wheel.y_m}, {0.0, 1.0, wheel.x_m}};
		const Eigen::Vector2d velocity{speed * std::cos(angle), speed * std::sin(angle)};
		normal.noalias() += rows.transpose() * rows;
		rhs.noalias() += rows.transpose() * velocity;
		sum_squared += velocity.squaredNorm();
		++valid_count;
	}
	if (!valid_count)
	{
		return {};
	}

	Eigen::JacobiSVD<Eigen::Matrix3d> svd(normal, Eigen::ComputeFullU | Eigen::ComputeFullV);
	svd.setThreshold(1e-10);
	const Eigen::Vector3d twist = svd.solve(rhs);
	const auto rank = static_cast<unsigned>(svd.rank());
	const double residual = std::max(0.0, sum_squared - 2 * twist.dot(rhs) + twist.dot(normal * twist));
	const auto & singular = svd.singularValues();
	const double condition = rank == 3 ? std::sqrt(singular[0] / singular[2]) : std::numeric_limits<double>::infinity();
	return {{twist[0], twist[1], twist[2]}, rank, std::sqrt(residual / valid_count), condition};
}

void SwerveTwistFilter::reset() noexcept
{
	filtered_ = {};
	initialized_ = false;
}

TwistEstimate SwerveTwistFilter::update(TwistEstimate measurement, double dt) noexcept
{
	if (!measurement.observable_rank || !isFinite(measurement.twist) || !std::isfinite(dt) || dt <= 0.0)
	{
		reset();
		return {};
	}
	constexpr double kTimeConstant = 0.06;
	const double alpha = initialized_ ? dt / (dt + kTimeConstant) : 1.0;
	filtered_.vx += alpha * (measurement.twist.vx - filtered_.vx);
	filtered_.vy += alpha * (measurement.twist.vy - filtered_.vy);
	filtered_.wz += alpha * (measurement.twist.wz - filtered_.wz);
	measurement.twist = filtered_;
	initialized_ = true;
	return measurement;
}

} // namespace unistackbot_chassis_plugins
