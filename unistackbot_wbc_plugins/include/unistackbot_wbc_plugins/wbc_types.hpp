#ifndef UNISTACKBOT_WBC_PLUGINS__WBC_TYPES_HPP_
#define UNISTACKBOT_WBC_PLUGINS__WBC_TYPES_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace unistackbot_wbc_plugins
{

struct CollisionSphereSpec
{
	std::string name;
	std::string frame;
	std::string group;
	Eigen::Vector3d offset = Eigen::Vector3d::Zero();
	double radius_m = 0.05;
};

struct CollisionPlaneSpec
{
	std::string name;
	std::string frame;
	std::string group;
	Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
	double offset_m = 0.0;
};

struct CollisionPairSpec
{
	std::string group_a;
	std::string group_b;
};

struct CollisionConfig
{
	bool enabled = false;
	double safety_distance_m = 0.025;
	double influence_distance_m = 0.12;
	double hard_stop_distance_m = 0.005;
	double barrier_gain = 10.0;
	double repulsion_weight = 5.0;
	double max_repulsion_velocity = 0.5;
	std::vector<CollisionSphereSpec> spheres;
	std::vector<CollisionPlaneSpec> planes;
	std::vector<CollisionPairSpec> checked_pairs;
};

struct EndEffectorTaskConfig
{
	std::string frame;
	double position_kp = 10.0;
	double orientation_kp = 6.0;
	double position_weight = 100.0;
	double orientation_weight = 20.0;
	double max_linear_error_m = 0.15;
	double max_angular_error_rad = 0.5;
	double max_linear_velocity_m_s = 0.5;
	double max_linear_acceleration_m_s2 = 2.0;
	double max_linear_jerk_m_s3 = 10.0;
	double max_angular_velocity_rad_s = 1.5;
	double max_angular_acceleration_rad_s2 = 6.0;
	double max_angular_jerk_rad_s3 = 30.0;
};

struct WbcConfig
{
	std::string urdf_path;
	double dt_s = 0.002;
	std::vector<std::string> joint_names;
	std::vector<double> min_position;
	std::vector<double> max_position;
	std::vector<double> max_velocity;
	std::vector<double> max_acceleration;
	std::vector<double> max_jerk;
	std::vector<double> home_position;
	std::vector<double> posture_weights;
	std::vector<EndEffectorTaskConfig> end_effectors;

	bool use_hqp = true;
	bool gravity_feedforward = false;
	double hqp_equality_slack = 1.0e-4;
	double soft_limit_margin_rad = 0.02;
	double velocity_damping_min = 1.0e-3;
	double velocity_damping_max = 0.5;
	double singularity_sigma_low = 0.02;
	double singularity_sigma_high = 0.10;
	double orientation_damping_gain = 0.25;
	double velocity_smoothing_weight = 0.05;
	double posture_kp = 1.5;
	double posture_weight = 0.2;
	double max_posture_velocity = 0.8;
	double joint_reach_tolerance = 5.0e-3;
	double cartesian_position_tolerance_m = 5.0e-3;
	double cartesian_orientation_tolerance_rad = 2.0e-2;
	double brake_velocity_threshold = 2.0e-2;

	CollisionConfig collision;
};

struct EndEffectorCommand
{
	Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
	Eigen::Vector3d linear_velocity_ff = Eigen::Vector3d::Zero();
	Eigen::Vector3d angular_velocity_ff = Eigen::Vector3d::Zero();
	bool enabled = true;
};

struct WbcStepOutput
{
	Eigen::VectorXd q_next;
	Eigen::VectorXd dq_cmd;
	Eigen::VectorXd ddq_cmd;
	Eigen::VectorXd gravity_effort;
	double min_singular_value = 0.0;
	double min_collision_distance_m = 1.0e6;
	bool collision_violation = false;
	bool solved = false;
};

} // namespace unistackbot_wbc_plugins

#endif // UNISTACKBOT_WBC_PLUGINS__WBC_TYPES_HPP_
