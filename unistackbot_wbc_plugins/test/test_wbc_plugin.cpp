#include "unistackbot_algorithm/control/algorithm.hpp"
#include "unistackbot_contract/plugin_export.hpp"
#include "unistackbot_wbc_plugins/wbc_solver.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <dlfcn.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

namespace
{

using namespace unistackbot_algorithm;
namespace fs = std::filesystem;

std::int64_t monotonicNs()
{
	timespec ts{};
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

template <std::size_t N> void copyText(char (&dest)[N], const std::string & src)
{
	assert(src.size() < N);
	std::memcpy(dest, src.c_str(), src.size() + 1);
}

std::string writePluginTestUrdf()
{
	const fs::path path = fs::temp_directory_path() / "unistackbot_wbc_plugin_test.urdf";
	std::ofstream out(path);
	out << R"URDF(<?xml version="1.0"?>
<robot name="plugin_test_upper_body">
  <link name="base_link"><inertial><mass value="10"/><origin xyz="0 0 0"/><inertia ixx="0.2" ixy="0" ixz="0" iyy="0.2" iyz="0" izz="0.2"/></inertial></link>
  <link name="torso_link1"><inertial><mass value="2"/><origin xyz="0 0 0.1"/><inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/></inertial></link>
  <link name="torso_link2"><inertial><mass value="2"/><origin xyz="0 0 0.1"/><inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/></inertial></link>
  <link name="torso_link3"><inertial><mass value="2"/><origin xyz="0 0 0.1"/><inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/></inertial></link>
  <link name="torso_link4"><inertial><mass value="3"/><origin xyz="0 0 0.1"/><inertia ixx="0.03" ixy="0" ixz="0" iyy="0.03" iyz="0" izz="0.03"/></inertial></link>
  <joint name="torso_joint1" type="revolute"><parent link="base_link"/><child link="torso_link1"/><origin xyz="0 0 0.3"/><axis xyz="0 1 0"/><limit lower="-1.2" upper="1.7" velocity="2.0" effort="80"/></joint>
  <joint name="torso_joint2" type="revolute"><parent link="torso_link1"/><child link="torso_link2"/><origin xyz="0 0 0.25"/><axis xyz="0 1 0"/><limit lower="-2.6" upper="2.6" velocity="2.0" effort="80"/></joint>
  <joint name="torso_joint3" type="revolute"><parent link="torso_link2"/><child link="torso_link3"/><origin xyz="0 0 0.25"/><axis xyz="0 1 0"/><limit lower="-1.6" upper="1.5" velocity="2.0" effort="80"/></joint>
  <joint name="torso_joint4" type="revolute"><parent link="torso_link3"/><child link="torso_link4"/><origin xyz="0 0 0.2"/><axis xyz="0 0 1"/><limit lower="-2.9" upper="2.9" velocity="2.0" effort="80"/></joint>
)URDF";

	auto addArm = [&](const std::string & side, double y_sign)
	{
		for (int i = 1; i <= 7; ++i)
		{
			out << "  <link name=\"" << side << "_arm_link" << i
				<< "\"><inertial><mass value=\"1\"/><origin xyz=\"0 0 0\"/><inertia ixx=\"0.01\" ixy=\"0\" ixz=\"0\" iyy=\"0.01\" iyz=\"0\" izz=\"0.01\"/></inertial></link>\n";
		}
		out << "  <joint name=\"" << side << "_arm_joint1\" type=\"revolute\"><parent link=\"torso_link4\"/><child link=\"" << side << "_arm_link1\"/><origin xyz=\"0 " << (y_sign * 0.22) << " 0.1\"/><axis xyz=\"0 1 0\"/><limit lower=\"-4.3\" upper=\"1.2\" velocity=\"3.0\" effort=\"50\"/></joint>\n";
		out << "  <joint name=\"" << side << "_arm_joint2\" type=\"revolute\"><parent link=\"" << side << "_arm_link1\"/><child link=\"" << side << "_arm_link2\"/><origin xyz=\"0 0 0\"/><axis xyz=\"1 0 0\"/><limit lower=\"-3.0\" upper=\"3.0\" velocity=\"3.0\" effort=\"50\"/></joint>\n";
		out << "  <joint name=\"" << side << "_arm_joint3\" type=\"revolute\"><parent link=\"" << side << "_arm_link2\"/><child link=\"" << side << "_arm_link3\"/><origin xyz=\"0 0 -0.28\"/><axis xyz=\"0 0 1\"/><limit lower=\"-2.3\" upper=\"2.3\" velocity=\"3.0\" effort=\"40\"/></joint>\n";
		out << "  <joint name=\"" << side << "_arm_joint4\" type=\"revolute\"><parent link=\"" << side << "_arm_link3\"/><child link=\"" << side << "_arm_link4\"/><origin xyz=\"0 0 0\"/><axis xyz=\"0 1 0\"/><limit lower=\"-2.0\" upper=\"0.3\" velocity=\"3.0\" effort=\"40\"/></joint>\n";
		out << "  <joint name=\"" << side << "_arm_joint5\" type=\"revolute\"><parent link=\"" << side << "_arm_link4\"/><child link=\"" << side << "_arm_link5\"/><origin xyz=\"0 0 -0.26\"/><axis xyz=\"0 0 1\"/><limit lower=\"-2.3\" upper=\"2.3\" velocity=\"3.0\" effort=\"20\"/></joint>\n";
		out << "  <joint name=\"" << side << "_arm_joint6\" type=\"revolute\"><parent link=\"" << side << "_arm_link5\"/><child link=\"" << side << "_arm_link6\"/><origin xyz=\"0 0 0\"/><axis xyz=\"0 1 0\"/><limit lower=\"-1.0\" upper=\"1.0\" velocity=\"3.0\" effort=\"20\"/></joint>\n";
		out << "  <joint name=\"" << side << "_arm_joint7\" type=\"revolute\"><parent link=\"" << side << "_arm_link6\"/><child link=\"" << side << "_arm_link7\"/><origin xyz=\"0 0 -0.08\"/><axis xyz=\"1 0 0\"/><limit lower=\"-1.5\" upper=\"1.5\" velocity=\"3.0\" effort=\"20\"/></joint>\n";
	};

	addArm("left", 1.0);
	addArm("right", -1.0);
	out << "</robot>\n";
	out.close();
	return path.string();
}

} // namespace

int main(int argc, char ** argv)
{
	assert(argc >= 3);
	const std::string plugin_path = argv[1];
	const std::string config_path = argv[2];
	const std::string urdf_path = writePluginTestUrdf();

	void * handle = dlopen(plugin_path.c_str(), RTLD_NOW | RTLD_LOCAL);
	assert(handle != nullptr);
	auto * list_fn = reinterpret_cast<ListAlgorithmPlugins>(dlsym(handle, "unistackbot_list_algorithm_plugins"));
	assert(list_fn != nullptr);
	std::size_t plugin_count = 0;
	const AlgorithmPluginDescriptor * desc = list_fn(&plugin_count);
	assert(desc != nullptr && plugin_count == 1);
	assert(desc->abi_version == kAlgorithmAbiVersion);
	assert(std::string(desc->name) == "unistackbot_wbc_plugins/wbc_arm");

	std::unique_ptr<ControlAlgorithm, void (*)(ControlAlgorithm *)> plugin(desc->create(), desc->destroy);
	assert(plugin != nullptr);

	const std::vector<std::string> joints = {
		"left_arm_joint1", "left_arm_joint2", "left_arm_joint3", "left_arm_joint4", "left_arm_joint5", "left_arm_joint6", "left_arm_joint7",
		"right_arm_joint1", "right_arm_joint2", "right_arm_joint3", "right_arm_joint4", "right_arm_joint5", "right_arm_joint6", "right_arm_joint7",
		"torso_joint1", "torso_joint2", "torso_joint3", "torso_joint4"};
	const std::size_t n = joints.size();

	std::unique_ptr<ResourceName[]> res_names(new ResourceName[n]);
	std::vector<std::uint8_t> masks(n, kChannelMaskPosition);
	std::vector<ObservationBinding> obs_bindings(n);
	std::vector<EndEffectorBinding> ee_bindings(2);
	for (std::size_t i = 0; i < n; ++i)
	{
		copyText(res_names[i], joints[i]);
		copyText(obs_bindings[i].resource, joints[i]);
		copyText(obs_bindings[i].interface_name, "position");
		obs_bindings[i].kind = FieldKind::kPosition;
		obs_bindings[i].unit = Unit::kRad;
	}
	copyText(ee_bindings[0].frame, "left_arm_link7");
	copyText(ee_bindings[1].frame, "right_arm_link7");

	AlgorithmConfig cfg{};
	cfg.abi_version = kAlgorithmAbiVersion;
	cfg.dt_s = 0.002;
	cfg.command_resources = {res_names.get(), n};
	cfg.command_channel_masks = {masks.data(), n};
	cfg.end_effectors = {ee_bindings.data(), ee_bindings.size()};
	cfg.observation_bindings = {obs_bindings.data(), obs_bindings.size()};
	copyText(cfg.model_path, urdf_path);
	copyText(cfg.private_config_path, config_path);

	const ConfigureResult conf = plugin->configure(cfg);
	assert(conf.code == Status::kOk);
	assert(conf.capabilities.semantic_version == kAlgorithmAbiVersion);
	assert(!conf.capabilities.rt_safe);
	assert(conf.capabilities.supports[static_cast<unsigned>(CommandType::kJointPlan)]);
	assert(conf.capabilities.supports[static_cast<unsigned>(CommandType::kCartesianPlan)]);
	assert(conf.capabilities.supports[static_cast<unsigned>(CommandType::kCartesianPlanOffset)]);

	// Activate at a bent-elbow safe posture.
	std::vector<ObservationField> fields(n);
	for (std::size_t i = 0; i < n; ++i)
	{
		fields[i].value = 0.0;
		fields[i].valid = true;
		fields[i].supported = true;
		fields[i].stamp_ns = 1;
		fields[i].sample_id = 1;
	}
	fields[1].value = 0.25;
	fields[3].value = -0.60;
	fields[8].value = -0.25;
	fields[10].value = -0.60;

	ObservationView obs{};
	obs.fields = {fields.data(), fields.size()};
	obs.snapshot_id = 1;
	obs.freshest_sample_id = 1;
	obs.anchor_valid = true;

	const ActivateResult act = plugin->activate(obs);
	assert(act.code == Status::kOk && act.module_initialized);

	std::vector<InterfaceReference> refs(n * 2);
	PlanResultDelivery receipts[8]{};
	EventOut events[8]{};

	auto stepOnce = [&](std::uint64_t stop_tx, CycleOutput & out)
	{
		CycleInput in{};
		in.observation = obs;
		in.observation.snapshot_id = ++obs.snapshot_id;
		in.actual_dt_s = 0.002;
		in.mode_epoch = 1;
		in.stop_transaction_id = stop_tx;
		out = {};
		out.refs = {refs.data(), 0, refs.size()};
		out.plan_results = {receipts, 0, 8};
		out.events = {events, 0, 8};
		const StepResult sr = plugin->step(in, out);
		assert(sr == StepResult::kNewReference);
		for (std::size_t i = 0; i < out.refs.count; ++i)
		{
			if (out.refs[i].channel == kChannelPosition)
			{
				fields[out.refs[i].resource_index].value = out.refs[i].value;
			}
		}
	};

	// 1. Holding stability check.
	CycleOutput out{};
	for (int i = 0; i < 10; ++i)
	{
		stepOnce(0, out);
		assert(out.state == AlgorithmState::kHolding);
		assert(std::abs(fields[3].value - (-0.60)) < 1.0e-7);
	}

	// 2. Joint plan execution + PlanResultDelivery receipt.
	std::vector<double> joint_vals(n, 0.0);
	for (std::size_t i = 0; i < n; ++i)
	{
		joint_vals[i] = fields[i].value;
	}
	joint_vals[0] = 0.20;
	joint_vals[7] = -0.20;
	AlgorithmCommand cmd{};
	cmd.type = CommandType::kJointPlan;
	cmd.request_id.bytes[0] = 0x11;
	cmd.generated_ns = monotonicNs();
	cmd.valid_for_ns = 1000000000ULL;
	cmd.speed_rate = 0.8;
	cmd.values = {joint_vals.data(), joint_vals.size()};
	const Admission adm_jp = plugin->submit(cmd, obs);
	assert(adm_jp.kind == AdmissionKind::kAccepted && adm_jp.module_sequence == 1);

	bool got_joint_receipt = false;
	for (int i = 0; i < 1500; ++i)
	{
		stepOnce(0, out);
		if (out.plan_results.count > 0)
		{
			const auto & rec = out.plan_results[0];
			assert(rec.valid && rec.finished && rec.target_reached && rec.error_code == PlanError::kNone);
			assert(rec.module_sequence == 1);
			got_joint_receipt = true;
			break;
		}
	}
	assert(got_joint_receipt);
	assert(std::abs(fields[0].value - 0.20) < 1.0e-3);
	assert(std::abs(fields[7].value - (-0.20)) < 1.0e-3);

	// 3. Cartesian plan offset (+5 cm X on both arms) + receipt.
	EndEffectorOffset offsets[2]{};
	offsets[0].end_effector_index = 0;
	offsets[0].xyz[0] = 0.05;
	offsets[1].end_effector_index = 1;
	offsets[1].xyz[0] = 0.05;
	AlgorithmCommand cart_cmd{};
	cart_cmd.type = CommandType::kCartesianPlanOffset;
	cart_cmd.request_id.bytes[0] = 0x22;
	cart_cmd.generated_ns = monotonicNs();
	cart_cmd.valid_for_ns = 1000000000ULL;
	cart_cmd.speed_rate = 0.6;
	cart_cmd.tcp_frame = false;
	cart_cmd.ee_offsets = {offsets, 2};
	const Admission adm_cp = plugin->submit(cart_cmd, obs);
	assert(adm_cp.kind == AdmissionKind::kAccepted && adm_cp.module_sequence == 2);

	bool got_cart_receipt = false;
	for (int i = 0; i < 2000; ++i)
	{
		stepOnce(0, out);
		if (out.plan_results.count > 0)
		{
			const auto & rec = out.plan_results[0];
			assert(rec.valid && rec.finished && rec.error_code == PlanError::kNone);
			assert(rec.target_reached);
			assert(rec.module_sequence == 2);
			got_cart_receipt = true;
			break;
		}
	}
	assert(got_cart_receipt);

	// 4. Stop handshake (stop_transaction_id echo + brake_complete) + Resume.
	AlgorithmCommand move_cmd = cmd;
	move_cmd.request_id.bytes[0] = 0x33;
	joint_vals[0] = -0.30;
	move_cmd.generated_ns = monotonicNs();
	const Admission adm_m = plugin->submit(move_cmd, obs);
	assert(adm_m.kind == AdmissionKind::kAccepted);
	for (int i = 0; i < 40; ++i)
	{
		stepOnce(0, out);
	}
	bool braked = false;
	bool saw_stopped_receipt = false;
	for (int i = 0; i < 500; ++i)
	{
		stepOnce(77, out);
		if (out.plan_results.count > 0 && out.plan_results[0].error_code == PlanError::kStopped)
		{
			saw_stopped_receipt = true;
		}
		if (out.brake_complete && out.stop_transaction_id_echo == 77 && out.state == AlgorithmState::kHolding)
		{
			braked = true;
			break;
		}
	}
	assert(braked && saw_stopped_receipt);

	AlgorithmCommand resume_cmd{};
	resume_cmd.type = CommandType::kResume;
	resume_cmd.generated_ns = monotonicNs();
	resume_cmd.valid_for_ns = 1000000000ULL;
	assert(plugin->submit(resume_cmd, obs).kind == AdmissionKind::kAccepted);

	DeactivateRequest deact_req{};
	copyText(deact_req.reason, "test_complete");
	deact_req.phase_deadline_ns = 500000000ULL;
	deact_req.allow_brake = true;
	const DeactivateResult deact = plugin->deactivate(deact_req);
	assert(deact.code == Status::kOk && deact.threads_stopped && deact.brake_state_reported);

	plugin.reset();
	dlclose(handle);
	std::cout << "test_wbc_plugin: ALL PASSED\n";
	return 0;
}
