#include "unistackbot_chassis_plugins/swerve_state_machine.hpp"

namespace unistackbot_chassis_plugins
{

void SwerveStateMachine::reset() noexcept
{
	state_ = SwerveState::kIdle;
}

void SwerveStateMachine::stop() noexcept
{
	if (state_ != SwerveState::kFault)
	{
		state_ = SwerveState::kSoftEstop;
	}
}

void SwerveStateMachine::fault() noexcept
{
	state_ = SwerveState::kFault;
}

SwerveState SwerveStateMachine::update(bool demand, bool stopped, bool reorient, bool aligned, bool anti_slip) noexcept
{
	if (state_ == SwerveState::kFault || state_ == SwerveState::kSoftEstop)
	{
		return state_;
	}
	if (!stopped && (!demand || reorient || state_ == SwerveState::kDecelerating))
	{
		state_ = SwerveState::kDecelerating;
	}
	else if (!demand)
	{
		state_ = anti_slip ? SwerveState::kAntiSlip : SwerveState::kIdle;
	}
	else if (!aligned && state_ != SwerveState::kRunning)
	{
		state_ = SwerveState::kSteerPrepare;
	}
	else
	{
		state_ = SwerveState::kRunning;
	}
	return state_;
}

} // namespace unistackbot_chassis_plugins
