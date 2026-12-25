#pragma once

namespace unistackbot_chassis_plugins
{

enum class SwerveState
{
	kIdle,
	kSteerPrepare,
	kRunning,
	kDecelerating,
	kSoftEstop,
	kFault,
	kAntiSlip,
};

class SwerveStateMachine
{
public:
	void reset() noexcept;
	void stop() noexcept;
	void fault() noexcept;
	[[nodiscard]] SwerveState update(bool demand, bool stopped, bool reorient, bool aligned, bool anti_slip) noexcept;
	[[nodiscard]] SwerveState state() const noexcept
	{
		return state_;
	}

private:
	SwerveState state_ = SwerveState::kIdle;
};

} // namespace unistackbot_chassis_plugins
