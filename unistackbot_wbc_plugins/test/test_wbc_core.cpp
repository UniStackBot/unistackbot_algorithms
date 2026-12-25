#include "unistackbot_wbc_plugins/motion_planner.hpp"
#include "unistackbot_wbc_plugins/wbc_solver.hpp"

#include <cassert>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace
{

using namespace unistackbot_wbc_plugins;
namespace fs = std::filesystem;

// Build a clean self-contained 18-DoF torso (4) + left arm (7) + right arm (7) URDF
// for morphology-blind offline testing (7-DoF, 14-DoF, and 18-DoF all reduced from one URDF).
std::string writeSyntheticUpperBodyUrdf()
{
	const fs::path path = fs::temp_directory_path() / "unistackbot_wbc_synthetic_18dof.urdf";
	std::ofstream out(path);
	out << R"URDF(<?xml version="1.0"?>
<robot name="synthetic_upper_body">
  <link name="base_link">
    <inertial><mass value="10.0"/><origin xyz="0 0 0"/><inertia ixx="0.2" ixy="0" ixz="0" iyy="0.2" iyz="0" izz="0.2"/></inertial>
  </link>
  <link name="torso_link1"><inertial><mass value="2.0"/><origin xyz="0 0 0.1"/><inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/></inertial></link>
  <link name="torso_link2"><inertial><mass value="2.0"/><origin xyz="0 0 0.1"/><inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/></inertial></link>
  <link name="torso_link3"><inertial><mass value="2.0"/><origin xyz="0 0 0.1"/><inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/></inertial></link>
  <link name="torso_link4"><inertial><mass value="3.0"/><origin xyz="0 0 0.1"/><inertia ixx="0.03" ixy="0" ixz="0" iyy="0.03" iyz="0" izz="0.03"/></inertial></link>
  <joint name="torso_joint1" type="revolute"><parent link="base_link"/><child link="torso_link1"/><origin xyz="0 0 0.3"/><axis xyz="0 1 0"/><limit lower="-1.2" upper="1.2" velocity="2.0" effort="80"/></joint>
  <joint name="torso_joint2" type="revolute"><parent link="torso_link1"/><child link="torso_link2"/><origin xyz="0 0 0.25"/><axis xyz="0 1 0"/><limit lower="-1.5" upper="1.5" velocity="2.0" effort="80"/></joint>
  <joint name="torso_joint3" type="revolute"><parent link="torso_link2"/><child link="torso_link3"/><origin xyz="0 0 0.25"/><axis xyz="0 1 0"/><limit lower="-1.5" upper="1.5" velocity="2.0" effort="80"/></joint>
  <joint name="torso_joint4" type="revolute"><parent link="torso_link3"/><child link="torso_link4"/><origin xyz="0 0 0.2"/><axis xyz="0 0 1"/><limit lower="-2.5" upper="2.5" velocity="2.0" effort="80"/></joint>
)URDF";

	auto addArm = [&](const std::string & side, double y_sign)
	{
		out << "  <link name=\"" << side << "_arm_link1\"><inertial><mass value=\"1.0\"/><origin xyz=\"0 0 0\"/><inertia ixx=\"0.01\" ixy=\"0\" ixz=\"0\" iyy=\"0.01\" iyz=\"0\" izz=\"0.01\"/></inertial></link>\n";
		out << "  <link name=\"" << side << "_arm_link2\"><inertial><mass value=\"1.0\"/><origin xyz=\"0 0 -0.1\"/><inertia ixx=\"0.01\" ixy=\"0\" ixz=\"0\" iyy=\"0.01\" iyz=\"0\" izz=\"0.01\"/></inertial></link>\n";
		out << "  <link name=\"" << side << "_arm_link3\"><inertial><mass value=\"1.0\"/><origin xyz=\"0 0 -0.1\"/><inertia ixx=\"0.01\" ixy=\"0\" ixz=\"0\" iyy=\"0.01\" iyz=\"0\" izz=\"0.01\"/></inertial></link>\n";
		out << "  <link name=\"" << side << "_arm_link4\"><inertial><mass value=\"1.0\"/><origin xyz=\"0 0 -0.1\"/><inertia ixx=\"0.01\" ixy=\"0\" ixz=\"0\" iyy=\"0.01\" iyz=\"0\" izz=\"0.01\"/></inertial></link>\n";
		out << "  <link name=\"" << side << "_arm_link5\"><inertial><mass value=\"0.8\"/><origin xyz=\"0 0 -0.1\"/><inertia ixx=\"0.01\" ixy=\"0\" ixz=\"0\" iyy=\"0.01\" iyz=\"0\" izz=\"0.01\"/></inertial></link>\n";
		out << "  <link name=\"" << side << "_arm_link6\"><inertial><mass value=\"0.6\"/><origin xyz=\"0 0 0\"/><inertia ixx=\"0.005\" ixy=\"0\" ixz=\"0\" iyy=\"0.005\" iyz=\"0\" izz=\"0.005\"/></inertial></link>\n";
		out << "  <link name=\"" << side << "_arm_link7\"><inertial><mass value=\"0.5\"/><origin xyz=\"0 0 -0.05\"/><inertia ixx=\"0.005\" ixy=\"0\" ixz=\"0\" iyy=\"0.005\" iyz=\"0\" izz=\"0.005\"/></inertial></link>\n";

		out << "  <joint name=\"" << side << "_arm_joint1\" type=\"revolute\"><parent link=\"torso_link4\"/><child link=\"" << side << "_arm_link1\"/><origin xyz=\"0 " << (y_sign * 0.22) << " 0.1\"/><axis xyz=\"0 1 0\"/><limit lower=\"-2.8\" upper=\"2.8\" velocity=\"3.0\" effort=\"50\"/></joint>\n";
		out << "  <joint name=\"" << side << "_arm_joint2\" type=\"revolute\"><parent link=\"" << side << "_arm_link1\"/><child link=\"" << side << "_arm_link2\"/><origin xyz=\"0 0 0\"/><axis xyz=\"1 0 0\"/><limit lower=\"-2.5\" upper=\"2.5\" velocity=\"3.0\" effort=\"50\"/></joint>\n";
		out << "  <joint name=\"" << side << "_arm_joint3\" type=\"revolute\"><parent link=\"" << side << "_arm_link2\"/><child link=\"" << side << "_arm_link3\"/><origin xyz=\"0 0 -0.28\"/><axis xyz=\"0 0 1\"/><limit lower=\"-2.5\" upper=\"2.5\" velocity=\"3.0\" effort=\"40\"/></joint>\n";
		out << "  <joint name=\"" << side << "_arm_joint4\" type=\"revolute\"><parent link=\"" << side << "_arm_link3\"/><child link=\"" << side << "_arm_link4\"/><origin xyz=\"0 0 0\"/><axis xyz=\"0 1 0\"/><limit lower=\"-2.2\" upper=\"0.5\" velocity=\"3.0\" effort=\"40\"/></joint>\n";
		out << "  <joint name=\"" << side << "_arm_joint5\" type=\"revolute\"><parent link=\"" << side << "_arm_link4\"/><child link=\"" << side << "_arm_link5\"/><origin xyz=\"0 0 -0.26\"/><axis xyz=\"0 0 1\"/><limit lower=\"-2.5\" upper=\"2.5\" velocity=\"3.0\" effort=\"20\"/></joint>\n";
		out << "  <joint name=\"" << side << "_arm_joint6\" type=\"revolute\"><parent link=\"" << side << "_arm_link5\"/><child link=\"" << side << "_arm_link6\"/><origin xyz=\"0 0 0\"/><axis xyz=\"0 1 0\"/><limit lower=\"-1.5\" upper=\"1.5\" velocity=\"3.0\" effort=\"20\"/></joint>\n";
		out << "  <joint name=\"" << side << "_arm_joint7\" type=\"revolute\"><parent link=\"" << side << "_arm_link6\"/><child link=\"" << side << "_arm_link7\"/><origin xyz=\"0 0 -0.08\"/><axis xyz=\"1 0 0\"/><limit lower=\"-1.5\" upper=\"1.5\" velocity=\"3.0\" effort=\"20\"/></joint>\n";
	};

	addArm("left", 1.0);
	addArm("right", -1.0);
	out << "</robot>\n";
	out.close();
	return path.string();
}

WbcConfig makeConfig(const std::string & urdf_path, const std::vector<std::string> & joints, const std::vector<std::string> & ee_frames)
{
	WbcConfig cfg{};
	cfg.urdf_path = urdf_path;
	cfg.dt_s = 0.002;
	cfg.joint_names = joints;
	const std::size_t n = joints.size();
	cfg.min_position.assign(n, -2.0);
	cfg.max_position.assign(n, 2.0);
	cfg.max_velocity.assign(n, 2.0);
	cfg.max_acceleration.assign(n, 8.0);
	cfg.max_jerk.assign(n, 40.0);
	cfg.home_position.assign(n, 0.0);
	cfg.posture_weights.assign(n, 1.0);
	for (std::size_t i = 0; i < n; ++i)
	{
		if (joints[i].find("joint4") != std::string::npos && joints[i].find("arm") != std::string::npos)
		{
			cfg.min_position[i] = -2.0;
			cfg.max_position[i] = 0.3;
			cfg.home_position[i] = -0.6;
		}
		if (joints[i].find("left_arm_joint2") != std::string::npos)
		{
			cfg.min_position[i] = -0.1;
			cfg.max_position[i] = 2.4;
			cfg.home_position[i] = 0.25;
		}
		if (joints[i].find("right_arm_joint2") != std::string::npos)
		{
			cfg.min_position[i] = -2.4;
			cfg.max_position[i] = 0.1;
			cfg.home_position[i] = -0.25;
		}
	}
	for (const auto & frame : ee_frames)
	{
		EndEffectorTaskConfig task{};
		task.frame = frame;
		task.position_kp = 12.0;
		task.orientation_kp = 8.0;
		task.position_weight = 100.0;
		task.orientation_weight = 20.0;
		cfg.end_effectors.push_back(task);
	}
	cfg.use_hqp = true;
	cfg.gravity_feedforward = true;
	return cfg;
}

void testMorphologyTracking(const std::string & urdf_path, const std::vector<std::string> & joints, const std::vector<std::string> & ee_frames)
{
	WbcConfig cfg = makeConfig(urdf_path, joints, ee_frames);
	WbcSolver solver;
	std::string err;
	assert(solver.configure(cfg, err));

	const Eigen::Index n = static_cast<Eigen::Index>(joints.size());
	Eigen::VectorXd q = Eigen::VectorXd::Map(cfg.home_position.data(), n);
	Eigen::VectorXd dq = Eigen::VectorXd::Zero(n);
	solver.reset(q, dq);

	std::vector<Eigen::Isometry3d> start_poses;
	assert(solver.computeForwardKinematics(q, start_poses));
	assert(start_poses.size() == ee_frames.size());

	// Verify gravity compensation is finite and nonzero.
	Eigen::VectorXd grav;
	assert(solver.computeGravityCompensation(q, grav));
	assert(grav.size() == n && grav.allFinite() && grav.norm() > 0.1);

	// Command a reachable Cartesian offset (+6 cm X, +4 cm Z, +0.15 rad yaw).
	std::vector<EndEffectorCommand> cmds(ee_frames.size());
	for (std::size_t k = 0; k < ee_frames.size(); ++k)
	{
		cmds[k].pose = start_poses[k];
		cmds[k].pose.translation() += Eigen::Vector3d(0.06, 0.0, 0.04);
		cmds[k].pose.linear() = Eigen::AngleAxisd(0.15, Eigen::Vector3d::UnitZ()).toRotationMatrix() * cmds[k].pose.linear();
		cmds[k].enabled = true;
	}

	WbcStepOutput out{};
	for (int step = 0; step < 500; ++step)
	{
		assert(solver.solveStep(q, dq, cmds, cfg.dt_s, out));
		assert(out.solved);
		assert(out.q_next.allFinite() && out.dq_cmd.allFinite());
		for (std::size_t i = 0; i < joints.size(); ++i)
		{
			assert(out.q_next(static_cast<Eigen::Index>(i)) >= cfg.min_position[i] - 1.0e-9);
			assert(out.q_next(static_cast<Eigen::Index>(i)) <= cfg.max_position[i] + 1.0e-9);
			assert(std::abs(out.dq_cmd(static_cast<Eigen::Index>(i))) <= cfg.max_velocity[i] + 1.0e-9);
		}
		q = out.q_next;
		dq = out.dq_cmd;
	}

	std::vector<Eigen::Isometry3d> final_poses;
	assert(solver.computeForwardKinematics(q, final_poses));
	for (std::size_t k = 0; k < ee_frames.size(); ++k)
	{
		const double pos_err = (final_poses[k].translation() - cmds[k].pose.translation()).norm();
		const Eigen::Quaterniond q_cur(final_poses[k].linear());
		const Eigen::Quaterniond q_des(cmds[k].pose.linear());
		const double rot_err = 2.0 * std::acos(std::clamp(std::abs(q_cur.dot(q_des)), 0.0, 1.0));
		assert(pos_err < 2.0e-3);
		assert(rot_err < 1.0e-2);
	}
}

void testCollisionAvoidance(const std::string & urdf_path)
{
	std::vector<std::string> joints = {
		"left_arm_joint1", "left_arm_joint2", "left_arm_joint3", "left_arm_joint4", "left_arm_joint5", "left_arm_joint6", "left_arm_joint7",
		"right_arm_joint1", "right_arm_joint2", "right_arm_joint3", "right_arm_joint4", "right_arm_joint5", "right_arm_joint6", "right_arm_joint7"};
	WbcConfig cfg = makeConfig(urdf_path, joints, {"left_arm_link7", "right_arm_link7"});
	cfg.collision.enabled = true;
	cfg.collision.safety_distance_m = 0.03;
	cfg.collision.influence_distance_m = 0.15;
	cfg.collision.hard_stop_distance_m = 0.005;
	cfg.collision.barrier_gain = 10.0;
	cfg.collision.repulsion_weight = 15.0;
	cfg.collision.max_repulsion_velocity = 0.5;
	cfg.collision.spheres = {
		{"left_wrist", "left_arm_link7", "left_arm", Eigen::Vector3d::Zero(), 0.06},
		{"right_wrist", "right_arm_link7", "right_arm", Eigen::Vector3d::Zero(), 0.06}};
	cfg.collision.checked_pairs = {{"left_arm", "right_arm"}};

	WbcSolver solver;
	std::string err;
	assert(solver.configure(cfg, err));

	Eigen::VectorXd q = Eigen::VectorXd::Map(cfg.home_position.data(), 14);
	Eigen::VectorXd dq = Eigen::VectorXd::Zero(14);
	solver.reset(q, dq);

	std::vector<Eigen::Isometry3d> poses;
	assert(solver.computeForwardKinematics(q, poses));

	// Drive both wrists directly toward the same center point (x=0.30, y=0.0, z=0.90).
	const Eigen::Vector3d mid = 0.5 * (poses[0].translation() + poses[1].translation());
	std::vector<EndEffectorCommand> cmds(2);
	for (std::size_t k = 0; k < 2; ++k)
	{
		cmds[k].pose = poses[k];
		cmds[k].pose.translation() = mid;
		cmds[k].enabled = true;
	}

	WbcStepOutput out{};
	double min_seen = 1.0e6;
	for (int step = 0; step < 300; ++step)
	{
		assert(solver.solveStep(q, dq, cmds, cfg.dt_s, out));
		assert(out.solved);
		min_seen = std::min(min_seen, out.min_collision_distance_m);
		q = out.q_next;
		dq = out.dq_cmd;
	}
	// Collision barrier must prevent interpenetration!
	assert(min_seen > 0.015);
}

void testSynchronizedMotionPlanner(const std::string & urdf_path)
{
	std::vector<std::string> joints = {
		"left_arm_joint1", "left_arm_joint2", "left_arm_joint3", "left_arm_joint4", "left_arm_joint5", "left_arm_joint6", "left_arm_joint7"};
	WbcConfig cfg = makeConfig(urdf_path, joints, {"left_arm_link7"});

	MotionPlanner planner;
	std::string err;
	assert(planner.configure(cfg, err));

	Eigen::VectorXd q0 = Eigen::VectorXd::Map(cfg.home_position.data(), 7);
	Eigen::VectorXd z7 = Eigen::VectorXd::Zero(7);
	planner.resetJoint(q0, z7, z7);

	Eigen::VectorXd q_tgt = q0;
	q_tgt(0) += 0.3;
	q_tgt(3) -= 0.2;
	assert(planner.setJointTarget(q_tgt, 0.8, 0.0, err));

	JointTrajectorySample sample{};
	int steps = 0;
	while (!sample.finished && steps < 2000)
	{
		assert(planner.stepJoint(sample));
		++steps;
	}
	assert(sample.finished);
	assert((sample.q - q_tgt).lpNorm<Eigen::Infinity>() < 1.0e-6);

	// Test Cartesian OTG translation + geodesic SLERP synchronization.
	std::vector<Eigen::Isometry3d> start(1, Eigen::Isometry3d::Identity());
	start[0].translation() = Eigen::Vector3d(0.3, 0.2, 0.8);
	planner.resetCartesian(start);

	std::vector<Eigen::Isometry3d> target = start;
	target[0].translation() += Eigen::Vector3d(0.10, -0.05, 0.08);
	target[0].linear() = Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitY()).toRotationMatrix();
	assert(planner.setCartesianTargets(target, 0.7, 0.0, err));

	std::vector<EndEffectorCommand> cmds;
	bool finished = false;
	steps = 0;
	while (!finished && steps < 2000)
	{
		assert(planner.stepCartesian(cmds, finished));
		++steps;
	}
	assert(finished);
	assert((cmds[0].pose.translation() - target[0].translation()).norm() < 1.0e-6);
}

} // namespace

int main()
{
	const std::string urdf = writeSyntheticUpperBodyUrdf();

	// 1. Single-arm 7-DoF reduced model.
	testMorphologyTracking(
		urdf, {"left_arm_joint1", "left_arm_joint2", "left_arm_joint3", "left_arm_joint4", "left_arm_joint5", "left_arm_joint6", "left_arm_joint7"}, {"left_arm_link7"});

	// 2. Dual-arm 14-DoF reduced model.
	testMorphologyTracking(
		urdf,
		{"left_arm_joint1", "left_arm_joint2", "left_arm_joint3", "left_arm_joint4", "left_arm_joint5", "left_arm_joint6", "left_arm_joint7", "right_arm_joint1", "right_arm_joint2",
		"right_arm_joint3", "right_arm_joint4", "right_arm_joint5", "right_arm_joint6", "right_arm_joint7"},
		{"left_arm_link7", "right_arm_link7"});

	// 3. Whole upper-body 18-DoF (dual-arm + 4-DoF torso).
	testMorphologyTracking(
		urdf,
		{"left_arm_joint1", "left_arm_joint2", "left_arm_joint3", "left_arm_joint4", "left_arm_joint5", "left_arm_joint6", "left_arm_joint7", "right_arm_joint1", "right_arm_joint2",
		"right_arm_joint3", "right_arm_joint4", "right_arm_joint5", "right_arm_joint6", "right_arm_joint7", "torso_joint1", "torso_joint2", "torso_joint3", "torso_joint4"},
		{"left_arm_link7", "right_arm_link7"});

	// 4. Optional real R1 Pro URDF check when provided via environment variable.
	if (const char * r1_urdf = std::getenv("R1_PRO_URDF"))
	{
		if (fs::is_regular_file(r1_urdf))
		{
			testMorphologyTracking(
				r1_urdf,
				{"left_arm_joint1", "left_arm_joint2", "left_arm_joint3", "left_arm_joint4", "left_arm_joint5", "left_arm_joint6", "left_arm_joint7", "right_arm_joint1",
				"right_arm_joint2", "right_arm_joint3", "right_arm_joint4", "right_arm_joint5", "right_arm_joint6", "right_arm_joint7", "torso_joint1", "torso_joint2",
				"torso_joint3", "torso_joint4"},
				{"left_arm_link7", "right_arm_link7"});
			std::cout << "test_wbc_core: real R1 Pro URDF 18-DoF verified\n";
		}
	}

	// 5. Self-collision barrier avoidance.
	testCollisionAvoidance(urdf);

	// 6. Synchronized Ruckig joint + Cartesian OTG.
	testSynchronizedMotionPlanner(urdf);

	// 7. Braking envelope sanity check.
	const double v_zero = WbcSolver::stoppingVelocityLimit(0.0, 2.0, 6.0, 30.0, 0.002);
	const double v_near = WbcSolver::stoppingVelocityLimit(0.01, 2.0, 6.0, 30.0, 0.002);
	const double v_far = WbcSolver::stoppingVelocityLimit(2.0, 2.0, 6.0, 30.0, 0.002);
	assert(v_zero == 0.0);
	assert(v_near > 0.0 && v_near < 2.0);
	assert(std::abs(v_far - 2.0) < 1.0e-6);

	std::cout << "test_wbc_core: ALL PASSED\n";
	return 0;
}
