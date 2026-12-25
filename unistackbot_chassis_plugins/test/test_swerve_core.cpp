#include "unistackbot_chassis_plugins/swerve_controller.hpp"

#include <cassert>
#include <cstdio>

using namespace unistackbot_chassis_plugins;

namespace
{

SwerveConfig geometry(std::size_t count)
{
	SwerveConfig config;
	config.wheels.resize(count);
	const double front = count == 3 ? 0.16897 : 0.32703;
	config.wheels[0].x_m = config.wheels[1].x_m = front;
	config.wheels[0].y_m = .28;
	config.wheels[1].y_m = -.28;
	if (count >= 3)
	{
		config.wheels[2].x_m = -.32703;
		if (count == 4)
		{
			config.wheels[2].y_m = .28;
			config.wheels[3].x_m = -.32703;
			config.wheels[3].y_m = -.28;
		}
	}
	return config;
}

void inverseAndForward(std::size_t count)
{
	auto config = geometry(count);
	config.wheel_direction_mode = 0;
	config.wheels[0].steer_direction = -1.0;
	config.wheels[0].steer_offset_rad = 0.15;
	config.wheels[1].drive_direction = -1.0;
	SwerveKinematics kinematics;
	kinematics.configure(config);
	std::vector<WheelState> measured(count);
	std::vector<WheelCommand> output(count);
	const Twist motions[] = {{.4, 0, 0}, {-.4, 0, 0}, {0, .3, 0}, {.2, -.3, 0}, {0, 0, .5}, {.3, .1, .4}};
	for (const auto motion : motions)
	{
		kinematics.solve(motion, measured, output);
		for (std::size_t index = 0; index < count; ++index)
		{
			assert(std::abs(output[index].drive_rad_s) <= config.max_drive_velocity_rad_s);
			measured[index] = {output[index].steer_rad, output[index].drive_rad_s, true};
		}
		const auto estimate = kinematics.estimateTwist(measured);
		assert(estimate.observable_rank == 3 && estimate.condition_number >= 1.0);
		assert(estimate.rms_error < 1e-6);
		assert(std::abs(estimate.twist.vx - motion.vx) < 1e-6);
		assert(std::abs(estimate.twist.vy - motion.vy) < 1e-6);
		assert(std::abs(estimate.twist.wz - motion.wz) < 1e-6);
	}
	for (std::size_t index = 1; index < measured.size(); ++index)
	{
		measured[index].drive_valid = false;
	}
	assert(kinematics.estimateTwist(measured).observable_rank == 2);
	std::printf("PASS inverse/forward N=%zu, signs, offsets and observable rank\n", count);
}

void partition()
{
	auto config = geometry(3);
	SwerveKinematics kinematics;
	kinematics.configure(config);
	std::vector<WheelState> measured(3);
	std::vector<WheelCommand> output(3);
	kinematics.solve({0.6, 0, 0}, measured, output);
	assert(kinematics.regime() == MotionRegime::kTranslationDominant);
	for (unsigned i = 1; i < config.regime_confirm_cycles; ++i)
	{
		kinematics.solve({0, 0, .8}, measured, output);
		assert(kinematics.regime() == MotionRegime::kTranslationDominant);
	}
	kinematics.solve({0, 0, .8}, measured, output);
	assert(kinematics.regime() == MotionRegime::kPureRotation);
	for (unsigned i = 0; i < config.regime_confirm_cycles; ++i)
	{
		kinematics.solve({.04, .02, .8}, measured, output);
	}
	assert(kinematics.regime() == MotionRegime::kRotationDominant);
	const double expected = output[0].steer_rad;
	kinematics.solve({config.wheels[0].y_m, -config.wheels[0].x_m, 1.0}, measured, output);
	assert(output[0].steer_rad == expected && output[0].drive_rad_s == 0.);
	std::puts("PASS three-way motion classification, confirmation and instantaneous-center hold");
}

void controllerTransitions()
{
	auto config = geometry(4);
	config.anti_slip_on_idle = true;
	constexpr double dt = .002;
	for (auto & wheel : config.wheels)
	{
		wheel.anti_slip_angle_rad = .4;
	}
	std::vector<WheelState> measured(config.wheels.size());
	SwerveController controller;
	assert(controller.configure(config));
	controller.reset(measured);
	auto simulate = [&](Twist target, int steps)
	{
		for (int i = 0; i < steps; ++i)
		{
			controller.update(target, measured, dt);
			const auto & commands = controller.commands();
			for (std::size_t index = 0; index < measured.size(); ++index)
			{
				assert(std::abs(commands[index].steer_rad - measured[index].steer_rad) <= config.max_steer_velocity_rad_s * dt + 1e-12);
				measured[index] = {commands[index].steer_rad, commands[index].drive_rad_s, true};
			}
		}
	};
	simulate({.4, 0, 0}, 550);
	assert(controller.state() == SwerveState::kRunning && measured[0].drive_rad_s > 4.5);
	simulate({0, .3, 0}, 1);
	assert(controller.state() == SwerveState::kDecelerating && measured[0].steer_rad == 0 && measured[0].drive_rad_s > 1.);
	bool saw_prepare = false;
	for (int step = 0; step < 1200; ++step)
	{
		simulate({0, .3, 0}, 1);
		saw_prepare |= controller.state() == SwerveState::kSteerPrepare;
	}
	assert(saw_prepare && controller.state() == SwerveState::kRunning && std::abs(measured[0].steer_rad) > 1.5);
	const double lock = measured[0].steer_rad;
	controller.stop();
	simulate({0, 0, 0}, 1);
	assert(controller.state() == SwerveState::kSoftEstop && std::abs(measured[0].drive_rad_s) > 1.0);
	simulate({0, 0, 0}, 1000);
	assert(controller.stopped() && measured[0].drive_rad_s == 0 && measured[0].steer_rad == lock);
	controller.reset(measured);
	simulate({}, 250);
	assert(controller.state() == SwerveState::kAntiSlip && measured[0].steer_rad == .4);
	std::puts("PASS rolling reorientation, rate limit, projected braking, latched stop and idle anti-slip");
}
} // namespace

int main()
{
	for (auto count : {2, 3, 4})
	{
		inverseAndForward(count);
	}
	partition();
	controllerTransitions();
}
