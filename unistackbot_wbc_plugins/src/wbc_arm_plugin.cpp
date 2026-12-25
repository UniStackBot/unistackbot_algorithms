#include "unistackbot_algorithm/control/algorithm.hpp"
#include "unistackbot_contract/plugin_export.hpp"
#include "unistackbot_wbc_plugins/motion_planner.hpp"
#include "unistackbot_wbc_plugins/wbc_solver.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace unistackbot_wbc_plugins
{
namespace
{

using namespace unistackbot_algorithm;
namespace fs = std::filesystem;

constexpr std::size_t kMissing = std::numeric_limits<std::size_t>::max();
constexpr double kMaxDt = 0.1;
constexpr std::int64_t kNanosecondsPerSecond = 1000000000;

std::int64_t monotonicNs() noexcept
{
	timespec stamp{};
	clock_gettime(CLOCK_MONOTONIC, &stamp);
	return stamp.tv_sec * kNanosecondsPerSecond + stamp.tv_nsec;
}

Admission accept(std::uint64_t module_sequence = 0) noexcept
{
	return {AdmissionKind::kAccepted, AdmissionReason::kNone, module_sequence, false};
}

Admission reject(AdmissionReason reason) noexcept
{
	return {AdmissionKind::kRejected, reason, 0, false};
}

bool validField(const ObservationView & observation, std::size_t index) noexcept
{
	return index < observation.fields.count && observation.fields[index].supported && observation.fields[index].valid && std::isfinite(observation.fields[index].value);
}

bool isZeroUuid(const Uuid & id) noexcept
{
	for (std::uint8_t byte : id.bytes)
	{
		if (byte != 0u)
		{
			return false;
		}
	}
	return true;
}

bool equalUuid(const Uuid & lhs, const Uuid & rhs) noexcept
{
	return std::memcmp(lhs.bytes, rhs.bytes, sizeof(lhs.bytes)) == 0;
}

std::string resolvePackageUri(const std::string & uri, const fs::path & base_dir)
{
	if (uri.empty())
	{
		return {};
	}
	if (uri.rfind("package://", 0) != 0)
	{
		const fs::path path(uri);
		if (path.is_absolute())
		{
			return path.string();
		}
		return (base_dir / path).lexically_normal().string();
	}

	const std::string relative = uri.substr(10);
	const auto sep = relative.find('/');
	if (sep == std::string::npos || sep == 0)
	{
		throw std::invalid_argument("invalid package URI: " + uri);
	}
	for (const char * key : {"AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH", "CMAKE_PREFIX_PATH"})
	{
		const char * env = std::getenv(key);
		if (!env)
		{
			continue;
		}
		std::istringstream stream(env);
		std::string prefix;
		while (std::getline(stream, prefix, ':'))
		{
			if (prefix.empty())
			{
				continue;
			}
			const fs::path candidate = fs::path(prefix) / "share" / relative;
			if (fs::is_regular_file(candidate))
			{
				return candidate.string();
			}
		}
	}
	throw std::invalid_argument("unable to resolve package URI: " + uri);
}

std::size_t observationIndex(const AlgorithmConfig & config, const std::string & resource, FieldKind kind)
{
	for (std::size_t i = 0; i < config.observation_bindings.count; ++i)
	{
		const auto & binding = config.observation_bindings[i];
		if (resource == binding.resource && binding.kind == kind)
		{
			return i;
		}
	}
	return kMissing;
}

Eigen::Vector3d readVec3(const YAML::Node & node, const Eigen::Vector3d & fallback)
{
	if (!node || !node.IsSequence() || node.size() != 3)
	{
		return fallback;
	}
	return Eigen::Vector3d(node[0].as<double>(), node[1].as<double>(), node[2].as<double>());
}

template <class T> void readOptional(const YAML::Node & node, const char * key, T & out)
{
	if (const auto value = node[key])
	{
		out = value.as<T>();
	}
}

WbcConfig loadWbcConfig(const AlgorithmConfig & config)
{
	const fs::path cfg_path(config.private_config_path);
	const auto doc = YAML::LoadFile(config.private_config_path);
	const auto root = doc["params"] ? doc["params"] : doc;
	if (!root.IsMap())
	{
		throw std::invalid_argument("expected YAML mapping for WBC configuration");
	}

	WbcConfig wbc{};
	wbc.dt_s = config.dt_s;

	std::string model_uri(config.model_path);
	if (model_uri.empty() && root["urdf_path"])
	{
		model_uri = root["urdf_path"].as<std::string>();
	}
	if (model_uri.empty())
	{
		throw std::invalid_argument("WBC plugin requires model_path or private urdf_path");
	}
	wbc.urdf_path = resolvePackageUri(model_uri, cfg_path.parent_path());

	// Controlled joint list follows AlgorithmConfig::command_resources order.
	const std::size_t dof = config.command_resources.count;
	wbc.joint_names.reserve(dof);
	for (std::size_t i = 0; i < dof; ++i)
	{
		wbc.joint_names.emplace_back(config.command_resources[i]);
	}

	// Default scalar joint limits (overridable per-joint via joints:<name> or vector arrays).
	const double default_min = root["default_min_position"] ? root["default_min_position"].as<double>() : -3.14159;
	const double default_max = root["default_max_position"] ? root["default_max_position"].as<double>() : 3.14159;
	const double default_vel = root["default_max_velocity"] ? root["default_max_velocity"].as<double>() : 2.0;
	const double default_acc = root["default_max_acceleration"] ? root["default_max_acceleration"].as<double>() : 6.0;
	const double default_jerk = root["default_max_jerk"] ? root["default_max_jerk"].as<double>() : 30.0;

	wbc.min_position.assign(dof, default_min);
	wbc.max_position.assign(dof, default_max);
	wbc.max_velocity.assign(dof, default_vel);
	wbc.max_acceleration.assign(dof, default_acc);
	wbc.max_jerk.assign(dof, default_jerk);
	wbc.home_position.assign(dof, 0.0);
	wbc.posture_weights.assign(dof, 1.0);

	if (const auto joints_node = root["joints"])
	{
		if (!joints_node.IsMap())
		{
			throw std::invalid_argument("joints must be a map keyed by joint name");
		}
		for (std::size_t i = 0; i < dof; ++i)
		{
			if (const auto jn = joints_node[wbc.joint_names[i]])
			{
				readOptional(jn, "min_position", wbc.min_position[i]);
				readOptional(jn, "max_position", wbc.max_position[i]);
				readOptional(jn, "min", wbc.min_position[i]);
				readOptional(jn, "max", wbc.max_position[i]);
				readOptional(jn, "max_velocity", wbc.max_velocity[i]);
				readOptional(jn, "max_acceleration", wbc.max_acceleration[i]);
				readOptional(jn, "max_jerk", wbc.max_jerk[i]);
				readOptional(jn, "home_position", wbc.home_position[i]);
				readOptional(jn, "posture_weight", wbc.posture_weights[i]);
			}
			wbc.home_position[i] = std::clamp(wbc.home_position[i], wbc.min_position[i], wbc.max_position[i]);
		}
	}

	// End-effector list: prefer AlgorithmConfig::end_effectors, fall back to YAML end_effectors list.
	std::unordered_map<std::string, YAML::Node> ee_yaml_by_frame;
	std::vector<std::string> yaml_ee_order;
	if (const auto ee_node = root["end_effectors"])
	{
		if (ee_node.IsSequence())
		{
			for (const auto & item : ee_node)
			{
				if (item.IsScalar())
				{
					const auto frame = item.as<std::string>();
					yaml_ee_order.push_back(frame);
				}
				else if (item.IsMap() && item["frame"])
				{
					const auto frame = item["frame"].as<std::string>();
					yaml_ee_order.push_back(frame);
					ee_yaml_by_frame.emplace(frame, YAML::Node(item));
				}
			}
		}
		else if (ee_node.IsMap())
		{
			for (const auto & entry : ee_node)
			{
				const auto frame = entry.first.as<std::string>();
				yaml_ee_order.push_back(frame);
				ee_yaml_by_frame.emplace(frame, YAML::Node(entry.second));
			}
		}
	}

	std::vector<std::string> ee_frames;
	if (config.end_effectors.count > 0)
	{
		for (std::size_t k = 0; k < config.end_effectors.count; ++k)
		{
			ee_frames.emplace_back(config.end_effectors[k].frame);
		}
	}
	else
	{
		ee_frames = yaml_ee_order;
	}
	if (ee_frames.empty())
	{
		throw std::invalid_argument("WBC plugin requires at least one end_effector frame");
	}

	for (const auto & frame : ee_frames)
	{
		EndEffectorTaskConfig task{};
		task.frame = frame;
		const auto it = ee_yaml_by_frame.find(frame);
		if (it != ee_yaml_by_frame.end() && it->second.IsMap())
		{
			const auto & item = it->second;
			readOptional(item, "position_kp", task.position_kp);
			readOptional(item, "orientation_kp", task.orientation_kp);
			readOptional(item, "position_weight", task.position_weight);
			readOptional(item, "orientation_weight", task.orientation_weight);
			readOptional(item, "max_linear_error_m", task.max_linear_error_m);
			readOptional(item, "max_angular_error_rad", task.max_angular_error_rad);
			readOptional(item, "max_linear_velocity_m_s", task.max_linear_velocity_m_s);
			readOptional(item, "max_linear_acceleration_m_s2", task.max_linear_acceleration_m_s2);
			readOptional(item, "max_linear_jerk_m_s3", task.max_linear_jerk_m_s3);
			readOptional(item, "max_angular_velocity_rad_s", task.max_angular_velocity_rad_s);
			readOptional(item, "max_angular_acceleration_rad_s2", task.max_angular_acceleration_rad_s2);
			readOptional(item, "max_angular_jerk_rad_s3", task.max_angular_jerk_rad_s3);
		}
		wbc.end_effectors.push_back(std::move(task));
	}

	// Global solver parameters.
	if (const auto solver = root["solver"])
	{
		readOptional(solver, "use_hqp", wbc.use_hqp);
		readOptional(solver, "gravity_feedforward", wbc.gravity_feedforward);
		readOptional(solver, "hqp_equality_slack", wbc.hqp_equality_slack);
		readOptional(solver, "soft_limit_margin_rad", wbc.soft_limit_margin_rad);
		readOptional(solver, "velocity_damping_min", wbc.velocity_damping_min);
		readOptional(solver, "velocity_damping_max", wbc.velocity_damping_max);
		readOptional(solver, "singularity_sigma_low", wbc.singularity_sigma_low);
		readOptional(solver, "singularity_sigma_high", wbc.singularity_sigma_high);
		readOptional(solver, "orientation_damping_gain", wbc.orientation_damping_gain);
		readOptional(solver, "velocity_smoothing_weight", wbc.velocity_smoothing_weight);
		readOptional(solver, "posture_kp", wbc.posture_kp);
		readOptional(solver, "posture_weight", wbc.posture_weight);
		readOptional(solver, "max_posture_velocity", wbc.max_posture_velocity);
		readOptional(solver, "joint_reach_tolerance", wbc.joint_reach_tolerance);
		readOptional(solver, "cartesian_position_tolerance_m", wbc.cartesian_position_tolerance_m);
		readOptional(solver, "cartesian_orientation_tolerance_rad", wbc.cartesian_orientation_tolerance_rad);
		readOptional(solver, "brake_velocity_threshold", wbc.brake_velocity_threshold);
	}

	// Optional collision configuration.
	if (const auto col = root["collision"])
	{
		readOptional(col, "enabled", wbc.collision.enabled);
		readOptional(col, "safety_distance_m", wbc.collision.safety_distance_m);
		readOptional(col, "influence_distance_m", wbc.collision.influence_distance_m);
		readOptional(col, "hard_stop_distance_m", wbc.collision.hard_stop_distance_m);
		readOptional(col, "barrier_gain", wbc.collision.barrier_gain);
		readOptional(col, "repulsion_weight", wbc.collision.repulsion_weight);
		readOptional(col, "max_repulsion_velocity", wbc.collision.max_repulsion_velocity);
		if (const auto spheres = col["spheres"])
		{
			for (const auto & item : spheres)
			{
				CollisionSphereSpec spec{};
				readOptional(item, "name", spec.name);
				spec.frame = item["frame"].as<std::string>();
				spec.group = item["group"].as<std::string>();
				spec.offset = readVec3(item["offset"], Eigen::Vector3d::Zero());
				spec.radius_m = item["radius_m"].as<double>();
				wbc.collision.spheres.push_back(std::move(spec));
			}
		}
		if (const auto planes = col["planes"])
		{
			for (const auto & item : planes)
			{
				CollisionPlaneSpec spec{};
				readOptional(item, "name", spec.name);
				spec.frame = item["frame"].as<std::string>();
				spec.group = item["group"].as<std::string>();
				spec.normal = readVec3(item["normal"], Eigen::Vector3d::UnitZ());
				readOptional(item, "offset_m", spec.offset_m);
				wbc.collision.planes.push_back(std::move(spec));
			}
		}
		if (const auto pairs = col["checked_pairs"])
		{
			for (const auto & item : pairs)
			{
				if (item.IsSequence() && item.size() == 2)
				{
					wbc.collision.checked_pairs.push_back({item[0].as<std::string>(), item[1].as<std::string>()});
				}
			}
		}
	}

	return wbc;
}

Eigen::Matrix3d rpyToRotation(const double rpy[3]) noexcept
{
	const Eigen::AngleAxisd roll(rpy[0], Eigen::Vector3d::UnitX());
	const Eigen::AngleAxisd pitch(rpy[1], Eigen::Vector3d::UnitY());
	const Eigen::AngleAxisd yaw(rpy[2], Eigen::Vector3d::UnitZ());
	return (yaw * pitch * roll).toRotationMatrix();
}

} // namespace

class WbcArmPlugin final : public ControlAlgorithm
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
				config.command_resources.count == 0 || config.command_channel_masks.count != config.command_resources.count)
			{
				throw std::invalid_argument("expected ABI v6, positive dt_s <= 0.1 s, and non-empty command resources");
			}

			wbc_config_ = loadWbcConfig(config);
			const std::size_t dof = wbc_config_.joint_names.size();
			bindings_.clear();
			bindings_.reserve(dof);
			joint_index_by_name_.clear();
			for (std::size_t i = 0; i < dof; ++i)
			{
				const std::uint8_t mask = config.command_channel_masks[i];
				if ((mask & kChannelMaskPosition) == 0u)
				{
					throw std::invalid_argument("WBC plugin requires position command channel for " + wbc_config_.joint_names[i]);
				}
				const std::size_t pos_obs = observationIndex(config, wbc_config_.joint_names[i], FieldKind::kPosition);
				if (pos_obs == kMissing)
				{
					throw std::invalid_argument("WBC plugin requires position observation binding for " + wbc_config_.joint_names[i]);
				}
				JointBinding binding{};
				binding.command_index = i;
				binding.channel_mask = mask;
				binding.pos_obs = pos_obs;
				binding.vel_obs = observationIndex(config, wbc_config_.joint_names[i], FieldKind::kVelocity);
				bindings_.push_back(binding);
				joint_index_by_name_[wbc_config_.joint_names[i]] = i;
			}

			std::string err;
			if (!solver_.configure(wbc_config_, err))
			{
				throw std::invalid_argument(err);
			}
			if (!planner_.configure(wbc_config_, err))
			{
				throw std::invalid_argument(err);
			}

			const Eigen::Index n = static_cast<Eigen::Index>(dof);
			meas_q_.setZero(n);
			meas_dq_.setZero(n);
			ref_q_.setZero(n);
			ref_dq_.setZero(n);
			ref_ddq_.setZero(n);
			ref_poses_.assign(wbc_config_.end_effectors.size(), Eigen::Isometry3d::Identity());
			servo_ee_cmds_.assign(wbc_config_.end_effectors.size(), EndEffectorCommand{});
			plan_target_q_.setZero(n);
			plan_target_poses_.assign(wbc_config_.end_effectors.size(), Eigen::Isometry3d::Identity());
			wbc_out_ = {};

			output_ttl_ns_ = static_cast<std::uint64_t>(std::max(0.050, config.dt_s * 10.0) * kNanosecondsPerSecond);
			configured_ = true;

			result.code = Status::kOk;
			result.capabilities.semantic_version = kAlgorithmAbiVersion;
			result.capabilities.rt_safe = false;
			result.capabilities.frozen_non_commanded_joints = true;
			result.capabilities.produces_reference_sequence = true;
			result.capabilities.min_dt_s = 1.0e-4;
			result.capabilities.max_dt_s = kMaxDt;
			for (auto type : {
					CommandType::kJointServo, CommandType::kCartesianServo, CommandType::kJointPlan, CommandType::kCartesianPlan, CommandType::kCartesianPlanOffset, CommandType::kCancelPlan,
					CommandType::kStop, CommandType::kResume})
			{
				result.capabilities.supports[static_cast<unsigned>(type)] = true;
			}
		}
		catch (const std::exception & err)
		{
			std::snprintf(result.reason, sizeof(result.reason), "%s", err.what());
		}
		return result;
	}

	[[nodiscard]] ActivateResult activate(const ObservationView & initial) override
	{
		ActivateResult result{};
		result.code = Status::kNotReady;
		if (!configured_ || !readObservation(initial))
		{
			std::snprintf(result.reason, sizeof(result.reason), "valid joint position anchors required");
			return result;
		}
		anchorAtMeasuredState();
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
			beginStop(PlanError::kStopped);
			return accept();
		}
		case CommandType::kResume:
		{
			if (!readObservation(observation) || (stop_latched_ && !brake_done_))
			{
				return reject(AdmissionReason::kNotReady);
			}
			anchorAtMeasuredState();
			return accept();
		}
		case CommandType::kCancelPlan:
		{
			if (active_plan_.active && (isZeroUuid(command.cancel_target) || equalUuid(command.cancel_target, active_plan_.request_id)))
			{
				finishActivePlan(PlanError::kStopped, false, false);
				startControlledBrake();
			}
			return accept();
		}
		case CommandType::kJointServo:
		{
			if (!checkCommandFreshness(command))
			{
				return reject(command.valid_for_ns == 0 || command.generated_ns <= 0 ? AdmissionReason::kInputInvalid : AdmissionReason::kExpired);
			}
			if (stop_latched_)
			{
				return reject(AdmissionReason::kSoftStop);
			}
			Eigen::VectorXd target = ref_q_;
			if (!parseJointTarget(command, target))
			{
				return reject(AdmissionReason::kInputInvalid);
			}
			const double speed = (std::isfinite(command.speed_rate) && command.speed_rate > 0.0) ? command.speed_rate : 1.0;
			std::string err;
			if (!planner_.setJointTarget(target, speed, 0.0, err))
			{
				return reject(AdmissionReason::kJointLimit);
			}
			if (active_plan_.active)
			{
				finishActivePlan(PlanError::kSuperseded, false, false);
			}
			mode_ = MotionMode::kJointServo;
			servo_issued_ns_ = command.generated_ns;
			servo_ttl_ns_ = command.valid_for_ns;
			return accept();
		}
		case CommandType::kJointPlan:
		{
			if (stop_latched_)
			{
				return reject(AdmissionReason::kSoftStop);
			}
			if (command.valid_for_ns == 0)
			{
				return reject(AdmissionReason::kInputInvalid);
			}
			Eigen::VectorXd target = ref_q_;
			if (!parseJointTarget(command, target))
			{
				return reject(AdmissionReason::kInputInvalid);
			}
			const double speed = (std::isfinite(command.speed_rate) && command.speed_rate > 0.0) ? command.speed_rate : 0.5;
			const double duration = (std::isfinite(command.plan_duration_s) && command.plan_duration_s > 0.0) ? command.plan_duration_s : 0.0;
			std::string err;
			if (!planner_.setJointTarget(target, speed, duration, err))
			{
				return reject(AdmissionReason::kJointLimit);
			}
			if (active_plan_.active)
			{
				finishActivePlan(PlanError::kSuperseded, false, false);
			}
			const std::uint64_t seq = ++plan_sequence_;
			active_plan_.active = true;
			active_plan_.is_cartesian = false;
			active_plan_.request_id = command.request_id;
			active_plan_.module_sequence = seq;
			plan_target_q_ = target;
			mode_ = MotionMode::kJointPlan;
			return accept(seq);
		}
		case CommandType::kCartesianServo:
		{
			if (!checkCommandFreshness(command))
			{
				return reject(command.valid_for_ns == 0 || command.generated_ns <= 0 ? AdmissionReason::kInputInvalid : AdmissionReason::kExpired);
			}
			if (stop_latched_)
			{
				return reject(AdmissionReason::kSoftStop);
			}
			std::vector<Eigen::Isometry3d> targets = ref_poses_;
			if (!parseCartesianTargets(command, targets))
			{
				return reject(AdmissionReason::kInputInvalid);
			}
			const double speed = (std::isfinite(command.speed_rate) && command.speed_rate > 0.0) ? command.speed_rate : 1.0;
			if (mode_ != MotionMode::kCartesianServo && mode_ != MotionMode::kCartesianPlan)
			{
				syncCartesianFromCurrentJoints();
			}
			std::string err;
			if (!planner_.setCartesianTargets(targets, speed, 0.0, err))
			{
				return reject(AdmissionReason::kInputInvalid);
			}
			if (active_plan_.active)
			{
				finishActivePlan(PlanError::kSuperseded, false, false);
			}
			mode_ = MotionMode::kCartesianServo;
			servo_issued_ns_ = command.generated_ns;
			servo_ttl_ns_ = command.valid_for_ns;
			return accept();
		}
		case CommandType::kCartesianPlan:
		case CommandType::kCartesianPlanOffset:
		{
			if (stop_latched_)
			{
				return reject(AdmissionReason::kSoftStop);
			}
			if (command.valid_for_ns == 0)
			{
				return reject(AdmissionReason::kInputInvalid);
			}
			if (mode_ != MotionMode::kCartesianServo && mode_ != MotionMode::kCartesianPlan)
			{
				syncCartesianFromCurrentJoints();
			}
			std::vector<Eigen::Isometry3d> targets = ref_poses_;
			const bool ok = (command.type == CommandType::kCartesianPlan) ? parseCartesianTargets(command, targets) : parseCartesianOffsets(command, targets);
			if (!ok)
			{
				return reject(AdmissionReason::kInputInvalid);
			}
			const double speed = (std::isfinite(command.speed_rate) && command.speed_rate > 0.0) ? command.speed_rate : 0.5;
			const double duration = (std::isfinite(command.plan_duration_s) && command.plan_duration_s > 0.0) ? command.plan_duration_s : 0.0;
			std::string err;
			if (!planner_.setCartesianTargets(targets, speed, duration, err))
			{
				return reject(AdmissionReason::kInputInvalid);
			}
			if (active_plan_.active)
			{
				finishActivePlan(PlanError::kSuperseded, false, false);
			}
			const std::uint64_t seq = ++plan_sequence_;
			active_plan_.active = true;
			active_plan_.is_cartesian = true;
			active_plan_.request_id = command.request_id;
			active_plan_.module_sequence = seq;
			plan_target_poses_ = targets;
			mode_ = MotionMode::kCartesianPlan;
			return accept(seq);
		}
		default:
		{
			return reject(AdmissionReason::kUnsupportedCmd);
		}
		}
	}

	[[nodiscard]] StepResult step(const CycleInput & input, CycleOutput & output) override
	{
		output.refs.count = 0;
		output.events.count = 0;
		output.plan_results.count = 0;

		if (!active_ || !output.refs.data || output.refs.capacity < bindings_.size())
		{
			return StepResult::kInputInvalid;
		}

		const bool obs_ok = readObservation(input.observation);
		if (!obs_ok)
		{
			beginStop(PlanError::kController);
		}

		if (input.stop_transaction_id != 0 && !stop_latched_)
		{
			beginStop(PlanError::kStopped);
		}

		const auto now_ns = monotonicNs();
		if ((mode_ == MotionMode::kJointServo || mode_ == MotionMode::kCartesianServo) && servo_ttl_ns_ > 0 &&
			now_ns >= servo_issued_ns_ && static_cast<std::uint64_t>(now_ns - servo_issued_ns_) >= servo_ttl_ns_)
		{
			servo_ttl_ns_ = 0;
			startControlledBrake();
		}

		const double dt = (std::isfinite(input.actual_dt_s) && input.actual_dt_s > 0.0 && input.actual_dt_s <= kMaxDt) ? input.actual_dt_s : wbc_config_.dt_s;

		if (mode_ == MotionMode::kBraking)
		{
			JointTrajectorySample sample{};
			if (planner_.stepJoint(sample))
			{
				ref_q_ = sample.q;
				ref_dq_ = sample.dq;
				ref_ddq_ = sample.ddq;
				if (sample.finished || ref_dq_.lpNorm<Eigen::Infinity>() < wbc_config_.brake_velocity_threshold)
				{
					ref_dq_.setZero();
					ref_ddq_.setZero();
					planner_.resetJoint(ref_q_, ref_dq_, ref_ddq_);
					mode_ = MotionMode::kHolding;
					brake_done_ = true;
				}
			}
			else
			{
				ref_dq_.setZero();
				ref_ddq_.setZero();
				mode_ = MotionMode::kHolding;
				brake_done_ = true;
			}
		}
		else if (mode_ == MotionMode::kJointServo || mode_ == MotionMode::kJointPlan)
		{
			JointTrajectorySample sample{};
			if (planner_.stepJoint(sample))
			{
				ref_q_ = sample.q;
				ref_dq_ = sample.dq;
				ref_ddq_ = sample.ddq;
				if (sample.finished)
				{
					ref_dq_.setZero();
					ref_ddq_.setZero();
					if (mode_ == MotionMode::kJointPlan && active_plan_.active)
					{
						const double err = (ref_q_ - plan_target_q_).lpNorm<Eigen::Infinity>();
						const bool reached = err <= wbc_config_.joint_reach_tolerance;
						finishActivePlan(PlanError::kNone, true, reached);
						mode_ = MotionMode::kHolding;
					}
					else if (mode_ == MotionMode::kJointServo)
					{
						mode_ = MotionMode::kHolding;
					}
				}
			}
			else
			{
				if (active_plan_.active)
				{
					finishActivePlan(PlanError::kPlanner, false, false);
				}
				startControlledBrake();
			}
		}
		else if (mode_ == MotionMode::kCartesianServo || mode_ == MotionMode::kCartesianPlan)
		{
			bool cart_finished = false;
			if (!planner_.stepCartesian(servo_ee_cmds_, cart_finished))
			{
				if (active_plan_.active)
				{
					finishActivePlan(PlanError::kPlanner, false, false);
				}
				startControlledBrake();
			}
			else
			{
				for (std::size_t k = 0; k < ref_poses_.size(); ++k)
				{
					ref_poses_[k] = servo_ee_cmds_[k].pose;
				}
				if (!solver_.solveStep(ref_q_, ref_dq_, servo_ee_cmds_, dt, wbc_out_) || !wbc_out_.solved || wbc_out_.collision_violation)
				{
					if (active_plan_.active)
					{
						finishActivePlan(PlanError::kController, false, false);
					}
					startControlledBrake();
				}
				else
				{
					ref_q_ = wbc_out_.q_next;
					ref_dq_ = wbc_out_.dq_cmd;
					ref_ddq_ = wbc_out_.ddq_cmd;
					planner_.resetJoint(ref_q_, ref_dq_, ref_ddq_);
					if (cart_finished)
					{
						std::vector<Eigen::Isometry3d> fk_poses;
						solver_.computeForwardKinematics(ref_q_, fk_poses);
						const bool reached = posesWithinTolerance(fk_poses, plan_target_poses_);
						const bool still = ref_dq_.lpNorm<Eigen::Infinity>() < wbc_config_.brake_velocity_threshold;
						if (mode_ == MotionMode::kCartesianPlan && active_plan_.active && (reached || still))
						{
							ref_dq_.setZero();
							ref_ddq_.setZero();
							planner_.resetJoint(ref_q_, ref_dq_, ref_ddq_);
							finishActivePlan(PlanError::kNone, true, reached);
							mode_ = MotionMode::kHolding;
						}
						else if (mode_ == MotionMode::kCartesianServo && still)
						{
							ref_dq_.setZero();
							ref_ddq_.setZero();
							mode_ = MotionMode::kHolding;
						}
					}
				}
			}
		}

		// Emit joint references cleanly (never emit nonzero velocity/effort while holding).
		const bool holding = (mode_ == MotionMode::kHolding);
		for (std::size_t i = 0; i < bindings_.size(); ++i)
		{
			const auto & bind = bindings_[i];
			const Eigen::Index idx = static_cast<Eigen::Index>(i);
			output.refs.data[output.refs.count++] = {bind.command_index, kChannelPosition, 0, ref_q_(idx), false};
			if ((bind.channel_mask & kChannelMaskVelocity) != 0u && output.refs.count < output.refs.capacity)
			{
				output.refs.data[output.refs.count++] = {bind.command_index, kChannelVelocity, 0, holding ? 0.0 : ref_dq_(idx), true};
			}
			if (!holding && wbc_config_.gravity_feedforward && (bind.channel_mask & kChannelMaskEffort) != 0u &&
				wbc_out_.gravity_effort.size() == ref_q_.size() && output.refs.count < output.refs.capacity)
			{
				output.refs.data[output.refs.count++] = {bind.command_index, kChannelEffort, 0, wbc_out_.gravity_effort(idx), true};
			}
		}

		// Deliver any queued plan receipts synchronously.
		while (!pending_receipts_.empty() && output.plan_results.data && output.plan_results.count < output.plan_results.capacity)
		{
			output.plan_results.data[output.plan_results.count++] = pending_receipts_.front();
			pending_receipts_.erase(pending_receipts_.begin());
		}

		const bool braking = (mode_ == MotionMode::kBraking);
		const bool running = !stop_latched_ && !holding && !braking;
		const bool stopped = holding && (ref_dq_.lpNorm<Eigen::Infinity>() < wbc_config_.brake_velocity_threshold);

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
		if (active_plan_.active)
		{
			finishActivePlan(PlanError::kShutdown, false, false);
		}
		if (request.allow_brake)
		{
			const auto start = monotonicNs();
			startControlledBrake();
			stop_latched_ = true;
			while (mode_ == MotionMode::kBraking && static_cast<std::uint64_t>(monotonicNs() - start) < request.phase_deadline_ns)
			{
				JointTrajectorySample sample{};
				if (!planner_.stepJoint(sample) || sample.finished || sample.dq.lpNorm<Eigen::Infinity>() < wbc_config_.brake_velocity_threshold)
				{
					ref_q_ = sample.q.size() == ref_q_.size() ? sample.q : ref_q_;
					ref_dq_.setZero();
					ref_ddq_.setZero();
					mode_ = MotionMode::kHolding;
					brake_done_ = true;
					break;
				}
				ref_q_ = sample.q;
				ref_dq_ = sample.dq;
				ref_ddq_ = sample.ddq;
			}
			if (mode_ == MotionMode::kBraking)
			{
				result.code = Status::kTimeout;
				std::snprintf(result.detail, sizeof(result.detail), "WBC brake exceeded deactivation budget");
				return result;
			}
			result.brake_state_reported = true;
		}
		active_ = false;
		result.code = Status::kOk;
		result.threads_stopped = true;
		return result;
	}

private:
	enum class MotionMode
	{
		kHolding = 0,
		kJointServo,
		kJointPlan,
		kCartesianServo,
		kCartesianPlan,
		kBraking
	};

	struct JointBinding
	{
		std::size_t command_index = kMissing;
		std::uint8_t channel_mask = 0;
		std::size_t pos_obs = kMissing;
		std::size_t vel_obs = kMissing;
	};

	struct ActivePlan
	{
		bool active = false;
		bool is_cartesian = false;
		Uuid request_id{};
		std::uint64_t module_sequence = 0;
	};

	bool checkCommandFreshness(const AlgorithmCommand & command) const noexcept
	{
		if (command.valid_for_ns == 0 || command.generated_ns <= 0)
		{
			return false;
		}
		const auto now_ns = monotonicNs();
		if (command.generated_ns > now_ns)
		{
			return false;
		}
		return static_cast<std::uint64_t>(now_ns - command.generated_ns) < command.valid_for_ns;
	}

	bool readObservation(const ObservationView & observation) noexcept
	{
		if (!observation.anchor_valid || !observation.fields.data)
		{
			return false;
		}
		for (std::size_t i = 0; i < bindings_.size(); ++i)
		{
			const auto & bind = bindings_[i];
			if (!validField(observation, bind.pos_obs))
			{
				return false;
			}
			const Eigen::Index idx = static_cast<Eigen::Index>(i);
			meas_q_(idx) = observation.fields[bind.pos_obs].value;
			meas_dq_(idx) = validField(observation, bind.vel_obs) ? observation.fields[bind.vel_obs].value : 0.0;
		}
		return true;
	}

	void anchorAtMeasuredState()
	{
		ref_q_ = meas_q_;
		for (std::size_t i = 0; i < bindings_.size(); ++i)
		{
			const Eigen::Index idx = static_cast<Eigen::Index>(i);
			ref_q_(idx) = std::clamp(ref_q_(idx), wbc_config_.min_position[i], wbc_config_.max_position[i]);
		}
		ref_dq_.setZero();
		ref_ddq_.setZero();
		solver_.reset(ref_q_, ref_dq_);
		planner_.resetJoint(ref_q_, ref_dq_, ref_ddq_);
		syncCartesianFromCurrentJoints();
		mode_ = MotionMode::kHolding;
		stop_latched_ = false;
		brake_done_ = true;
		servo_issued_ns_ = 0;
		servo_ttl_ns_ = 0;
		active_plan_ = {};
	}

	void syncCartesianFromCurrentJoints()
	{
		solver_.computeForwardKinematics(ref_q_, ref_poses_);
		planner_.resetCartesian(ref_poses_);
	}

	void startControlledBrake()
	{
		if (ref_dq_.lpNorm<Eigen::Infinity>() < wbc_config_.brake_velocity_threshold)
		{
			ref_dq_.setZero();
			ref_ddq_.setZero();
			planner_.resetJoint(ref_q_, ref_dq_, ref_ddq_);
			mode_ = MotionMode::kHolding;
			brake_done_ = true;
			return;
		}
		std::string err;
		if (planner_.startJointBrake(ref_q_, ref_dq_, ref_ddq_, err))
		{
			mode_ = MotionMode::kBraking;
			brake_done_ = false;
		}
		else
		{
			ref_dq_.setZero();
			ref_ddq_.setZero();
			planner_.resetJoint(ref_q_, ref_dq_, ref_ddq_);
			mode_ = MotionMode::kHolding;
			brake_done_ = true;
		}
	}

	void beginStop(PlanError reason)
	{
		stop_latched_ = true;
		servo_ttl_ns_ = 0;
		if (active_plan_.active)
		{
			finishActivePlan(reason, false, false);
		}
		startControlledBrake();
	}

	void finishActivePlan(PlanError error_code, bool reference_finished, bool target_reached)
	{
		if (!active_plan_.active)
		{
			return;
		}
		PlanResultDelivery delivery{};
		delivery.valid = true;
		delivery.request_id = active_plan_.request_id;
		delivery.module_sequence = active_plan_.module_sequence;
		delivery.error_code = error_code;
		delivery.reject_code = 0;
		delivery.finished = true;
		delivery.reference_finished = reference_finished;
		delivery.target_reached = target_reached;
		pending_receipts_.push_back(delivery);
		active_plan_ = {};
	}

	bool parseJointTarget(const AlgorithmCommand & command, Eigen::VectorXd & target_out) const
	{
		if (command.values.count == 0 || !command.values.data)
		{
			return false;
		}
		if (command.joint_targets.count == 0)
		{
			if (command.values.count != bindings_.size())
			{
				return false;
			}
			for (std::size_t i = 0; i < bindings_.size(); ++i)
			{
				if (!std::isfinite(command.values[i]))
				{
					return false;
				}
				target_out(static_cast<Eigen::Index>(i)) = command.values[i];
			}
			return true;
		}
		if (command.joint_targets.count != command.values.count || !command.joint_targets.data)
		{
			return false;
		}
		for (std::size_t i = 0; i < command.joint_targets.count; ++i)
		{
			if (!std::isfinite(command.values[i]))
			{
				return false;
			}
			const auto it = joint_index_by_name_.find(std::string(command.joint_targets[i]));
			if (it == joint_index_by_name_.end())
			{
				return false;
			}
			target_out(static_cast<Eigen::Index>(it->second)) = command.values[i];
		}
		return true;
	}

	bool parseCartesianTargets(const AlgorithmCommand & command, std::vector<Eigen::Isometry3d> & targets_out) const
	{
		if (command.ee_targets.count == 0 || !command.ee_targets.data)
		{
			return false;
		}
		for (std::size_t i = 0; i < command.ee_targets.count; ++i)
		{
			const auto & src = command.ee_targets[i];
			if (src.end_effector_index >= targets_out.size())
			{
				return false;
			}
			Eigen::Vector3d pos(src.position[0], src.position[1], src.position[2]);
			// ABI v6 quaternion order is [x, y, z, w].
			Eigen::Quaterniond quat(src.quaternion[3], src.quaternion[0], src.quaternion[1], src.quaternion[2]);
			if (!pos.allFinite() || !quat.coeffs().allFinite() || quat.norm() < 1.0e-6)
			{
				return false;
			}
			quat.normalize();
			targets_out[src.end_effector_index].setIdentity();
			targets_out[src.end_effector_index].translation() = pos;
			targets_out[src.end_effector_index].linear() = quat.toRotationMatrix();
		}
		return true;
	}

	bool parseCartesianOffsets(const AlgorithmCommand & command, std::vector<Eigen::Isometry3d> & targets_out) const
	{
		if (command.ee_offsets.count == 0 || !command.ee_offsets.data)
		{
			return false;
		}
		for (std::size_t i = 0; i < command.ee_offsets.count; ++i)
		{
			const auto & src = command.ee_offsets[i];
			if (src.end_effector_index >= targets_out.size())
			{
				return false;
			}
			const Eigen::Vector3d dxyz(src.xyz[0], src.xyz[1], src.xyz[2]);
			if (!dxyz.allFinite() || !std::isfinite(src.rpy[0]) || !std::isfinite(src.rpy[1]) || !std::isfinite(src.rpy[2]))
			{
				return false;
			}
			const Eigen::Matrix3d drot = rpyToRotation(src.rpy);
			Eigen::Isometry3d & pose = targets_out[src.end_effector_index];
			if (command.tcp_frame)
			{
				Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
				delta.translation() = dxyz;
				delta.linear() = drot;
				pose = pose * delta;
			}
			else
			{
				pose.translation() += dxyz;
				pose.linear() = drot * pose.linear();
			}
		}
		return true;
	}

	bool posesWithinTolerance(const std::vector<Eigen::Isometry3d> & current, const std::vector<Eigen::Isometry3d> & target) const noexcept
	{
		if (current.size() != target.size())
		{
			return false;
		}
		for (std::size_t k = 0; k < current.size(); ++k)
		{
			const double pos_err = (current[k].translation() - target[k].translation()).norm();
			const Eigen::Quaterniond q_cur(current[k].linear());
			const Eigen::Quaterniond q_tgt(target[k].linear());
			const double rot_err = 2.0 * std::acos(std::clamp(std::abs(q_cur.normalized().dot(q_tgt.normalized())), 0.0, 1.0));
			if (pos_err > wbc_config_.cartesian_position_tolerance_m || rot_err > wbc_config_.cartesian_orientation_tolerance_rad)
			{
				return false;
			}
		}
		return true;
	}

	WbcConfig wbc_config_{};
	WbcSolver solver_;
	MotionPlanner planner_;
	std::vector<JointBinding> bindings_;
	std::unordered_map<std::string, std::size_t> joint_index_by_name_;

	Eigen::VectorXd meas_q_;
	Eigen::VectorXd meas_dq_;
	Eigen::VectorXd ref_q_;
	Eigen::VectorXd ref_dq_;
	Eigen::VectorXd ref_ddq_;
	std::vector<Eigen::Isometry3d> ref_poses_;
	std::vector<EndEffectorCommand> servo_ee_cmds_;
	Eigen::VectorXd plan_target_q_;
	std::vector<Eigen::Isometry3d> plan_target_poses_;
	WbcStepOutput wbc_out_{};

	MotionMode mode_ = MotionMode::kHolding;
	ActivePlan active_plan_{};
	std::vector<PlanResultDelivery> pending_receipts_;
	std::uint64_t plan_sequence_ = 0;
	std::uint64_t sequence_ = 0;
	std::int64_t servo_issued_ns_ = 0;
	std::uint64_t servo_ttl_ns_ = 0;
	std::uint64_t output_ttl_ns_ = 0;
	bool configured_ = false;
	bool active_ = false;
	bool stop_latched_ = false;
	bool brake_done_ = true;
};

} // namespace unistackbot_wbc_plugins

UNISTACKBOT_EXPORT_ALGORITHM(unistackbot_wbc_plugins::WbcArmPlugin, "unistackbot_wbc_plugins/wbc_arm")
