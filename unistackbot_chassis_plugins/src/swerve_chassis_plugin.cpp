#include "unistackbot_algorithm/control/algorithm.hpp"
#include "unistackbot_chassis_plugins/swerve_controller.hpp"
#include "unistackbot_contract/plugin_export.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <ctime>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <unordered_set>

#include <yaml-cpp/yaml.h>

namespace unistackbot_chassis_plugins
{
namespace
{
using namespace unistackbot_algorithm;

constexpr std::size_t kMissing = std::numeric_limits<std::size_t>::max();
constexpr double kMaxDt = 0.1;
constexpr double kBrakeWheelSpeed = 0.08;
constexpr std::int64_t kNanosecondsPerSecond = 1000000000;

struct Binding
{
	std::size_t steer_command = kMissing;
	std::size_t drive_command = kMissing;
	std::size_t steer_observation = kMissing;
	std::size_t drive_observation = kMissing;
};

std::int64_t monotonicNs() noexcept
{
	timespec stamp{};
	clock_gettime(CLOCK_MONOTONIC, &stamp);
	return stamp.tv_sec * kNanosecondsPerSecond + stamp.tv_nsec;
}

template <class T> void read(const YAML::Node & node, const char * key, T & out)
{
	if (const auto value = node[key])
	{
		out = value.as<T>();
	}
}

void checkFields(const YAML::Node & node, std::initializer_list<std::string_view> known)
{
	if (!node.IsMap())
	{
		throw std::invalid_argument("expected configuration mapping");
	}
	std::unordered_set<std::string> seen;
	for (const auto & entry : node)
	{
		const auto name = entry.first.as<std::string>();
		if (!seen.insert(name).second || std::find(known.begin(), known.end(), name) == known.end())
		{
			throw std::invalid_argument("unknown or duplicate setting: " + name);
		}
	}
}

void loadPlanner(const YAML::Node & node, PlannerConfig & planner)
{
	checkFields(
		node, {"max_linear_speed", "max_angular_speed", "linear_acceleration", "angular_acceleration", "linear_deceleration", "angular_deceleration", "linear_jerk", "angular_jerk", "directions"});
	read(node, "max_linear_speed", planner.max_linear_speed);
	read(node, "max_angular_speed", planner.max_angular_speed);
	read(node, "linear_acceleration", planner.linear_acceleration);
	read(node, "angular_acceleration", planner.angular_acceleration);
	read(node, "linear_deceleration", planner.linear_deceleration);
	read(node, "angular_deceleration", planner.angular_deceleration);
	read(node, "linear_jerk", planner.linear_jerk);
	read(node, "angular_jerk", planner.angular_jerk);
	if (const auto directions = node["directions"])
	{
		constexpr std::array<const char *, static_cast<std::size_t>(MotionKind::kCount)> names{"forward", "reverse", "left", "right", "rotate", "diagonal", "translation_arc", "rotation_arc"};
		checkFields(directions, {"forward", "reverse", "left", "right", "rotate", "diagonal", "translation_arc", "rotation_arc"});
		for (std::size_t i = 0; i < names.size(); ++i)
		{
			if (const auto limits = directions[names[i]])
			{
				checkFields(limits, {"speed_scale", "acceleration_scale", "deceleration_scale"});
				read(limits, "speed_scale", planner.modes[i].speed_scale);
				read(limits, "acceleration_scale", planner.modes[i].acceleration_scale);
				read(limits, "deceleration_scale", planner.modes[i].deceleration_scale);
			}
		}
	}
}

SwerveConfig loadConfig(const char * path)
{
	const auto document = YAML::LoadFile(path);
	const auto node = document["params"] ? document["params"] : document;
	checkFields(
		node,
		{"wheel_radius_m", "max_drive_velocity_rad_s", "max_steer_velocity_rad_s", "prepare_error_rad", "reorient_error_rad", "branch_hysteresis_rad", "near_icr_speed_m_s", "regime_confirm_cycles",
		"wheel_direction_mode", "simultaneous_drive", "anti_slip_on_idle", "planner", "wheels"});
	SwerveConfig config;
	config.wheel_radius_m = node["wheel_radius_m"].as<double>();
	config.max_drive_velocity_rad_s = node["max_drive_velocity_rad_s"].as<double>();
	read(node, "max_steer_velocity_rad_s", config.max_steer_velocity_rad_s);
	read(node, "prepare_error_rad", config.prepare_error_rad);
	read(node, "reorient_error_rad", config.reorient_error_rad);
	read(node, "branch_hysteresis_rad", config.branch_hysteresis_rad);
	read(node, "near_icr_speed_m_s", config.near_icr_speed_m_s);
	read(node, "regime_confirm_cycles", config.regime_confirm_cycles);
	read(node, "wheel_direction_mode", config.wheel_direction_mode);
	read(node, "simultaneous_drive", config.simultaneous_drive);
	read(node, "anti_slip_on_idle", config.anti_slip_on_idle);
	if (const auto limits = node["planner"])
	{
		loadPlanner(limits, config.planner);
	}
	const auto wheels = node["wheels"];
	if (!wheels.IsSequence())
	{
		throw std::invalid_argument("wheels must be a sequence");
	}
	for (const auto & item : wheels)
	{
		checkFields(item, {"steer_joint", "wheel_joint", "x_m", "y_m", "min_steer_rad", "max_steer_rad", "steer_offset_rad", "steer_direction", "drive_direction", "anti_slip_angle_rad"});
		WheelConfig wheel;
		wheel.steer_joint = item["steer_joint"].as<std::string>();
		wheel.wheel_joint = item["wheel_joint"].as<std::string>();
		wheel.x_m = item["x_m"].as<double>();
		wheel.y_m = item["y_m"].as<double>();
		wheel.min_steer_rad = item["min_steer_rad"].as<double>();
		wheel.max_steer_rad = item["max_steer_rad"].as<double>();
		read(item, "steer_offset_rad", wheel.steer_offset_rad);
		read(item, "steer_direction", wheel.steer_direction);
		read(item, "drive_direction", wheel.drive_direction);
		read(item, "anti_slip_angle_rad", wheel.anti_slip_angle_rad);
		config.wheels.push_back(std::move(wheel));
	}
	return config;
}

std::size_t commandIndex(const AlgorithmConfig & config, const std::string & name, std::uint8_t mask)
{
	for (std::size_t index = 0; index < config.command_resources.count; ++index)
	{
		if (name == config.command_resources[index] && config.command_channel_masks[index] & mask)
		{
			return index;
		}
	}
	return kMissing;
}

std::size_t observationIndex(const AlgorithmConfig & config, const std::string & name, const char * field, Unit unit)
{
	const auto interface = name + "/" + field;
	for (std::size_t index = 0; index < config.observation_bindings.count; ++index)
	{
		const auto & binding = config.observation_bindings[index];
		if (name == binding.resource && binding.unit == unit && (binding.interface_name == interface || std::string_view(binding.interface_name) == field))
		{
			return index;
		}
	}
	return kMissing;
}

Admission accept() noexcept
{
	return {AdmissionKind::kAccepted, AdmissionReason::kNone, 0, false};
}

Admission reject(AdmissionReason reason) noexcept
{
	return {AdmissionKind::kRejected, reason, 0, false};
}

bool validField(const ObservationView & observation, std::size_t index) noexcept
{
	return index < observation.fields.count && observation.fields[index].supported && observation.fields[index].valid && std::isfinite(observation.fields[index].value);
}
} // namespace

class SwerveChassisPlugin final : public ControlAlgorithm
{
public:
	[[nodiscard]] ConfigureResult configure(const AlgorithmConfig & config) override
	{
		configured_ = false;
		active_ = false;
		ConfigureResult result{};
		result.code = Status::kInvalid;
		try
		{
			if (config.abi_version != kAlgorithmAbiVersion || !std::isfinite(config.dt_s) || config.dt_s <= 0.0 || config.dt_s > kMaxDt ||
				config.command_channel_masks.count != config.command_resources.count)
			{
				throw std::invalid_argument("expected ABI v6, a positive cycle <= 100 ms and command channel masks");
			}
			const auto settings = loadConfig(config.private_config_path);
			std::unordered_set<std::string> seen;
			std::vector<Binding> bindings;
			for (const auto & wheel : settings.wheels)
			{
				if (wheel.steer_joint.empty() || wheel.wheel_joint.empty() || !seen.insert(wheel.steer_joint).second || !seen.insert(wheel.wheel_joint).second)
				{
					throw std::invalid_argument("wheel modules require unique steering and drive resources");
				}
				const Binding binding{
					commandIndex(config, wheel.steer_joint, kChannelMaskPosition), commandIndex(config, wheel.wheel_joint, kChannelMaskVelocity),
					observationIndex(config, wheel.steer_joint, "position", Unit::kRad), observationIndex(config, wheel.wheel_joint, "velocity", Unit::kRadPerS)};
				if (binding.steer_command == kMissing || binding.drive_command == kMissing || binding.steer_observation == kMissing)
				{
					throw std::invalid_argument("missing steering position or drive velocity binding for " + wheel.steer_joint + "/" + wheel.wheel_joint);
				}
				bindings.push_back(binding);
			}
			if (!controller_.configure(settings))
			{
				throw std::invalid_argument("invalid wheel geometry, planner or steering limits");
			}
			bindings_ = std::move(bindings);
			wheel_state_.assign(bindings_.size(), {});
			configured_dt_ = config.dt_s;
			output_ttl_ns_ = static_cast<std::uint64_t>(std::max(0.020, config.dt_s * 3) * kNanosecondsPerSecond);
			configured_ = true;
			result.code = Status::kOk;
			result.capabilities.semantic_version = kAlgorithmAbiVersion;
			result.capabilities.rt_safe = true;
			result.capabilities.frozen_non_commanded_joints = true;
			result.capabilities.produces_reference_sequence = true;
			result.capabilities.min_dt_s = 0.000001;
			result.capabilities.max_dt_s = kMaxDt;
			for (auto type : {CommandType::kBodyTwist, CommandType::kStop, CommandType::kResume})
			{
				result.capabilities.supports[static_cast<unsigned>(type)] = true;
			}
		}
		catch (const std::exception & error)
		{
			std::snprintf(result.reason, sizeof(result.reason), "%s", error.what());
		}
		return result;
	}

	[[nodiscard]] ActivateResult activate(const ObservationView & initial) override
	{
		ActivateResult result{};
		result.code = Status::kNotReady;
		if (!configured_ || !readObservation(initial))
		{
			std::snprintf(result.reason, sizeof(result.reason), "valid steering anchors required");
			return result;
		}
		resetAtObservation();
		active_ = true;
		result.code = Status::kOk;
		result.module_initialized = true;
		return result;
	}

	[[nodiscard]] Admission submit(const AlgorithmCommand & command, const ObservationView & observation) override
	{
		if (!active_)
		{
			return reject(AdmissionReason::kNotReady);
		}
		switch (command.type)
		{
		case CommandType::kStop:
		{
			latched_ = true;
			target_ = {};
			controller_.stop();
			return accept();
		}
		case CommandType::kResume:
		{
			if (!readObservation(observation) || (latched_ && !controller_.stopped()))
			{
				return reject(AdmissionReason::kNotReady);
			}
			resetAtObservation();
			return accept();
		}
		case CommandType::kBodyTwist:
		{
			const Twist target{command.twist[0], command.twist[1], command.twist[5]};
			if (!isFinite(target) || !command.valid_for_ns || command.generated_ns <= 0)
			{
				return reject(AdmissionReason::kInputInvalid);
			}
			const auto now = monotonicNs();
			if (command.generated_ns > now)
			{
				return reject(AdmissionReason::kInputInvalid);
			}
			const auto age = static_cast<std::uint64_t>(now - command.generated_ns);
			if (age >= command.valid_for_ns)
			{
				return reject(AdmissionReason::kExpired);
			}
			if (latched_)
			{
				return reject(AdmissionReason::kSoftStop);
			}
			target_ = target;
			issued_ns_ = command.generated_ns;
			ttl_ns_ = command.valid_for_ns;
			return accept();
		}
		default:
		{
			return reject(AdmissionReason::kUnsupportedCmd);
		}
		}
	}

	[[nodiscard]] StepResult step(const CycleInput & input, CycleOutput & output) override
	{
		output.refs.count = output.events.count = output.plan_results.count = 0;
		if (!active_ || !output.refs.data || output.refs.capacity < 2 * bindings_.size())
		{
			return StepResult::kInputInvalid;
		}
		const auto now = monotonicNs();
		const bool observation_valid = readObservation(input.observation);
		if (!observation_valid)
		{
			controller_.fault();
			latched_ = true;
			target_ = {};
		}
		if (ttl_ns_ && static_cast<std::uint64_t>(now - issued_ns_) >= ttl_ns_)
		{
			ttl_ns_ = 0;
			target_ = {};
		}
		if (input.stop_transaction_id != 0 && !latched_)
		{
			latched_ = true;
			target_ = {};
			controller_.stop();
		}
		if (observation_valid)
		{
			controller_.update(target_, wheel_state_, input.actual_dt_s);
		}
		const bool wheels_still = std::all_of(
			wheel_state_.begin(), wheel_state_.end(),
			[](const WheelState & wheel)
			{
				return !wheel.drive_valid || std::abs(wheel.drive_rad_s) < kBrakeWheelSpeed;
			});
		const auto state = controller_.state();
		const bool fault = state == SwerveState::kFault;
		const bool stopped = fault || (controller_.stopped() && wheels_still);
		const bool braking = (latched_ || state == SwerveState::kDecelerating) && !stopped;
		const bool running = !latched_ && (state == SwerveState::kRunning || state == SwerveState::kSteerPrepare || state == SwerveState::kAntiSlip);

		const auto & commands = controller_.commands();
		for (std::size_t index = 0; index < commands.size(); ++index)
		{
			output.refs.data[output.refs.count++] = {bindings_[index].steer_command, 0, 0, commands[index].steer_rad, false};
			output.refs.data[output.refs.count++] = {bindings_[index].drive_command, 1, 0, commands[index].drive_rad_s, false};
		}
		output.reference_sequence = ++sequence_;
		output.used_snapshot_id = input.observation.snapshot_id;
		output.used_freshest_sample_id = input.observation.freshest_sample_id;
		output.generated_ns = monotonicNs();
		output.valid_for_ns = output_ttl_ns_;
		output.output_epoch = input.mode_epoch;
		output.stop_transaction_id_echo = input.stop_transaction_id;
		output.state = braking ? AlgorithmState::kStopping : (running ? AlgorithmState::kRunning : AlgorithmState::kHolding);
		output.output_class = braking ? OutputClass::kBraking : (running ? OutputClass::kNormal : OutputClass::kHolding);
		output.brake_complete = !running && stopped;
		return StepResult::kNewReference;
	}

	[[nodiscard]] DeactivateResult deactivate(const DeactivateRequest & request) override
	{
		DeactivateResult result{};
		if (request.allow_brake)
		{
			const auto start = monotonicNs();
			controller_.stop();
			target_ = {};
			latched_ = true;
			// The host has closed the step gate. Settle the planner internally within the lifecycle budget.
			// This acknowledgement describes its terminal command, not measured hardware standstill.
			while (!controller_.stopped() && static_cast<std::uint64_t>(monotonicNs() - start) < request.phase_deadline_ns)
			{
				controller_.update({}, wheel_state_, configured_dt_);
			}
			if (!controller_.stopped())
			{
				result.code = Status::kTimeout;
				std::snprintf(result.detail, sizeof(result.detail), "swerve brake exceeded deactivation budget");
				return result;
			}
			result.brake_state_reported = true;
		}
		active_ = false;
		target_ = {};
		result.code = Status::kOk;
		result.threads_stopped = true;
		return result;
	}

private:
	void resetAtObservation() noexcept
	{
		controller_.reset(wheel_state_);
		target_ = {};
		issued_ns_ = 0;
		ttl_ns_ = 0;
		latched_ = false;
	}

	[[nodiscard]] bool readObservation(const ObservationView & observation) noexcept
	{
		if (!observation.anchor_valid || !observation.fields.data)
		{
			return false;
		}
		for (std::size_t index = 0; index < wheel_state_.size(); ++index)
		{
			const auto & bind = bindings_[index];
			if (!validField(observation, bind.steer_observation))
			{
				return false;
			}
			auto & wheel = wheel_state_[index];
			wheel.steer_rad = observation.fields[bind.steer_observation].value;
			wheel.drive_valid = validField(observation, bind.drive_observation);
			wheel.drive_rad_s = wheel.drive_valid ? observation.fields[bind.drive_observation].value : 0.0;
		}
		return true;
	}

	SwerveController controller_;
	std::vector<Binding> bindings_;
	std::vector<WheelState> wheel_state_;
	Twist target_{};
	std::int64_t issued_ns_ = 0;
	std::uint64_t ttl_ns_ = 0;
	std::uint64_t output_ttl_ns_ = 0;
	std::uint64_t sequence_ = 0;
	double configured_dt_ = .002;
	bool configured_ = false;
	bool active_ = false;
	bool latched_ = false;
};

} // namespace unistackbot_chassis_plugins

UNISTACKBOT_EXPORT_ALGORITHM(unistackbot_chassis_plugins::SwerveChassisPlugin, "unistackbot_chassis_plugins/swerve_chassis")
