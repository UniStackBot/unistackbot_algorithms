#pragma once

#include "unistackbot_chassis_plugins/swerve_kinematics.hpp"
#include "unistackbot_chassis_plugins/swerve_state_machine.hpp"
#include "unistackbot_chassis_plugins/swerve_trajectory_planner.hpp"

namespace unistackbot_chassis_plugins
{

class SwerveController
{
public:
	[[nodiscard]] bool configure(const SwerveConfig & config);
	void reset(const std::vector<WheelState> & measured) noexcept;
	void stop() noexcept;
	void fault() noexcept;
	void update(Twist demand, const std::vector<WheelState> & measured, double dt) noexcept;
	[[nodiscard]] const std::vector<WheelCommand> & commands() const noexcept
	{
		return output_;
	}
	[[nodiscard]] SwerveState state() const noexcept
	{
		return state_.state();
	}
	[[nodiscard]] bool stopped() const noexcept
	{
		return planner_.stopped();
	}
	[[nodiscard]] TwistEstimate estimate(const std::vector<WheelState> & measured, double dt) noexcept
	{
		return filter_.update(kinematics_.estimateTwist(measured), dt);
	}

private:
	SwerveConfig config_;
	SwerveKinematics kinematics_;
	SwerveTrajectoryPlanner planner_;
	SwerveStateMachine state_;
	SwerveTwistFilter filter_;
	std::vector<WheelCommand> targets_;
	std::vector<WheelCommand> output_;
	std::vector<double> locked_angles_;
	bool projection_locked_ = false;
};

} // namespace unistackbot_chassis_plugins
