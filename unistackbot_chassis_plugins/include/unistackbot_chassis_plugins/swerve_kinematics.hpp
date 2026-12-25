#pragma once

#include "unistackbot_chassis_plugins/swerve_types.hpp"

namespace unistackbot_chassis_plugins
{

class SwerveKinematics
{
public:
	void configure(const SwerveConfig & config);
	void reset() noexcept;
	void solve(Twist twist, const std::vector<WheelState> & measured, std::vector<WheelCommand> & output) noexcept;
	[[nodiscard]] double steeringError(Twist twist, const std::vector<WheelState> & measured) const noexcept;
	[[nodiscard]] double project(Twist twist, std::size_t index, double steer_rad) const noexcept;
	[[nodiscard]] TwistEstimate estimateTwist(const std::vector<WheelState> & measured) const noexcept;
	[[nodiscard]] MotionRegime regime() const noexcept
	{
		return regime_;
	}

private:
	struct WheelMemory
	{
		double angle = 0.0;
		bool initialized = false;
		bool frozen = false;
		unsigned release_cycles = 0;
	};

	[[nodiscard]] double selectAngle(Twist twist, std::size_t index, double measured) const noexcept;
	void updateRegime(Twist twist) noexcept;

	SwerveConfig config_;
	std::vector<WheelMemory> memory_;
	double chassis_radius_ = 0.0;
	MotionRegime regime_ = MotionRegime::kTranslationDominant;
	MotionRegime candidate_ = MotionRegime::kTranslationDominant;
	unsigned confirm_cycles_ = 0;
};

class SwerveTwistFilter
{
public:
	void reset() noexcept;
	[[nodiscard]] TwistEstimate update(TwistEstimate measurement, double dt) noexcept;

private:
	Twist filtered_{};
	bool initialized_ = false;
};

} // namespace unistackbot_chassis_plugins
