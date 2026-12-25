#include "unistackbot_contract/plugin_export.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <memory>

using namespace unistackbot_algorithm;

extern "C" const AlgorithmPluginDescriptor * unistackbot_list_algorithm_plugins(std::size_t *);

namespace
{
std::int64_t now()
{
	timespec stamp{};
	clock_gettime(CLOCK_MONOTONIC, &stamp);
	return stamp.tv_sec * 1000000000 + stamp.tv_nsec;
}
} // namespace

int main(int argc, char ** argv)
{
	assert(argc == 3);
	std::size_t count = 0;
	const auto * descriptor = unistackbot_list_algorithm_plugins(&count);
	assert(count == 1 && descriptor->abi_version == kAlgorithmAbiVersion);
	assert(std::strcmp(descriptor->name, "unistackbot_chassis_plugins/swerve_chassis") == 0);
	std::unique_ptr<ControlAlgorithm, decltype(descriptor->destroy)> algorithm(descriptor->create(), descriptor->destroy);
	ResourceName resources[] = {"wheel_motor_joint2", "steer_motor_joint3", "steer_motor_joint1", "wheel_motor_joint1", "steer_motor_joint2", "wheel_motor_joint3"};
	const std::uint8_t masks[]{2, 1, 1, 2, 1, 2};
	ObservationBinding bindings[6]{};
	const std::array observations{4u, 3u, 0u, 2u, 5u, 1u};
	for (std::size_t index = 0; index < observations.size(); ++index)
	{
		const auto resource = observations[index];
		const bool velocity = masks[resource] == 2;
		std::strcpy(bindings[index].resource, resources[resource]);
		std::strcpy(bindings[index].interface_name, velocity ? "velocity" : "position");
		bindings[index].unit = velocity ? Unit::kRadPerS : Unit::kRad;
		bindings[index].kind = velocity ? FieldKind::kVelocity : FieldKind::kPosition;
	}
	AlgorithmConfig config{};
	config.abi_version = kAlgorithmAbiVersion;
	config.dt_s = .002;
	config.command_resources = {resources, 6};
	config.command_channel_masks = {masks, 6};
	config.observation_bindings = {bindings, 6};
	assert(std::strlen(argv[2]) < sizeof(config.private_config_path));
	std::strcpy(config.private_config_path, argv[2]);
	const auto result = algorithm->configure(config);
	if (result.code != Status::kOk)
	{
		std::fprintf(stderr, "configure: %s\n", result.reason);
	}
	assert(result.code == Status::kOk && result.capabilities.rt_safe);
	assert(result.capabilities.supports[static_cast<unsigned>(CommandType::kBodyTwist)]);
	ObservationField samples[6]{};
	for (auto & sample : samples)
	{
		sample.valid = sample.supported = true;
	}
	CycleInput in{};
	in.actual_dt_s = .002;
	in.mode_epoch = 9;
	in.observation.fields = {samples, 6};
	in.observation.anchor_valid = true;
	assert(algorithm->activate(in.observation).code == Status::kOk);

	InterfaceReference refs[6]{};
	CycleOutput out{};
	out.refs = {refs, 0, 6};
	auto tick = [&]
	{
		assert(algorithm->step(in, out) == StepResult::kNewReference);
		assert(out.refs.count == 6 && out.output_epoch == 9 && out.valid_for_ns > 0);
		assert(refs[0].resource_index == 2 && refs[0].channel == 0);
		assert(refs[1].resource_index == 3 && refs[1].channel == 1);
		for (const auto & ref : refs)
		{
			for (std::size_t row = 0; row < observations.size(); ++row)
			{
				if (observations[row] == ref.resource_index)
				{
					samples[row].value = ref.value;
				}
			}
		}
	};
	AlgorithmCommand command{};
	command.type = CommandType::kBodyTwist;
	command.generated_ns = now() - 1000000;
	command.valid_for_ns = 1;
	command.twist[0] = .1;
	assert(algorithm->submit(command, in.observation).reason == AdmissionReason::kExpired);
	command.generated_ns = now();
	command.valid_for_ns = 1000000000;
	assert(algorithm->submit(command, in.observation).kind == AdmissionKind::kAccepted);
	for (int cycle = 0; cycle < 300; ++cycle)
	{
		tick();
	}
	assert(refs[1].value > 1.0);
	command.generated_ns = now();
	command.valid_for_ns = 20000000;
	assert(algorithm->submit(command, in.observation).kind == AdmissionKind::kAccepted);
	const timespec wait{0, 30000000};
	nanosleep(&wait, nullptr);
	tick();
	assert(refs[1].value > 0.0 && out.output_class == OutputClass::kBraking);
	for (int cycle = 0; cycle < 1100; ++cycle)
	{
		tick();
	}
	assert(refs[1].value == 0.0 && out.state == AlgorithmState::kHolding);
	command.generated_ns = now();
	command.valid_for_ns = 1000000000;
	assert(algorithm->submit(command, in.observation).kind == AdmissionKind::kAccepted);
	for (int cycle = 0; cycle < 300; ++cycle)
	{
		tick();
	}
	command.type = CommandType::kStop;
	in.stop_transaction_id = 42;
	assert(algorithm->submit(command, in.observation).kind == AdmissionKind::kAccepted);
	tick();
	assert(out.state == AlgorithmState::kStopping && out.output_class == OutputClass::kBraking);
	for (int cycle = 0; cycle < 1000 && !out.brake_complete; ++cycle)
	{
		tick();
	}
	assert(out.brake_complete && out.stop_transaction_id_echo == 42 && out.state == AlgorithmState::kHolding);
	command.type = CommandType::kResume;
	in.observation.anchor_valid = false;
	assert(algorithm->submit(command, in.observation).reason == AdmissionReason::kNotReady);
	in.observation.anchor_valid = true;
	in.stop_transaction_id = 0;
	assert(algorithm->submit(command, in.observation).kind == AdmissionKind::kAccepted);
	tick();
	assert(out.output_class == OutputClass::kHolding && refs[1].value == 0);
	DeactivateRequest stop{};
	stop.allow_brake = true;
	stop.phase_deadline_ns = 100000000;
	const auto deactivated = algorithm->deactivate(stop);
	assert(deactivated.threads_stopped && deactivated.brake_state_reported);
	std::puts("PASS ABI v6, resource order, expired command, braking and re-anchor");
}
