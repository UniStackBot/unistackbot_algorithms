#pragma once

#include "unistackbot_chassis_plugins/swerve_types.hpp"

namespace unistackbot_chassis_plugins
{

class SwerveTrajectoryPlanner
{
public:
	void configure(PlannerConfig config) noexcept;
	void reset() noexcept;
	[[nodiscard]] Twist update(Twist target, double dt) noexcept;
	[[nodiscard]] bool stopped() const noexcept;
	[[nodiscard]] Twist velocity() const noexcept
	{
		return velocity_;
	}
	[[nodiscard]] static MotionKind classify(Twist target) noexcept;

private:
	PlannerConfig config_{};
	Twist velocity_{};
	Twist acceleration_{};
	MotionKind last_motion_ = MotionKind::kForward;
};

} // namespace unistackbot_chassis_plugins
