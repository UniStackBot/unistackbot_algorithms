#ifndef UNISTACKBOT_WBC_PLUGINS__MOTION_PLANNER_HPP_
#define UNISTACKBOT_WBC_PLUGINS__MOTION_PLANNER_HPP_

#include "unistackbot_wbc_plugins/wbc_types.hpp"

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <ruckig/ruckig.hpp>

namespace unistackbot_wbc_plugins
{

struct JointTrajectorySample
{
	Eigen::VectorXd q;
	Eigen::VectorXd dq;
	Eigen::VectorXd ddq;
	bool finished = false;
};

// Ruckig-based dynamic N-DoF joint OTG + synchronized K-EE Cartesian OTG (3K position + K geodesic rotation).
class MotionPlanner
{
public:
	bool configure(const WbcConfig & config, std::string & error_message);

	void resetJoint(const Eigen::VectorXd & q, const Eigen::VectorXd & dq, const Eigen::VectorXd & ddq);

	void resetCartesian(const std::vector<Eigen::Isometry3d> & poses);

	bool setJointTarget(const Eigen::VectorXd & target_q, double speed_rate, double min_duration_s, std::string & error_message);

	bool startJointBrake(const Eigen::VectorXd & q, const Eigen::VectorXd & dq, const Eigen::VectorXd & ddq, std::string & error_message);

	bool stepJoint(JointTrajectorySample & sample);

	bool setCartesianTargets(const std::vector<Eigen::Isometry3d> & target_poses, double speed_rate, double min_duration_s, std::string & error_message);

	bool stepCartesian(std::vector<EndEffectorCommand> & commands_out, bool & finished_out);

	const std::vector<Eigen::Isometry3d> & currentCartesianPoses() const noexcept
	{
		return current_poses_;
	}

	std::size_t dof() const noexcept
	{
		return dof_;
	}

	std::size_t endEffectorCount() const noexcept
	{
		return ee_count_;
	}

private:
	bool configured_ = false;
	std::size_t dof_ = 0;
	std::size_t ee_count_ = 0;
	WbcConfig config_{};

	std::unique_ptr<ruckig::Ruckig<ruckig::DynamicDOFs>> joint_otg_;
	std::unique_ptr<ruckig::InputParameter<ruckig::DynamicDOFs>> joint_input_;
	std::unique_ptr<ruckig::OutputParameter<ruckig::DynamicDOFs>> joint_output_;

	std::unique_ptr<ruckig::Ruckig<ruckig::DynamicDOFs>> cartesian_otg_;
	std::unique_ptr<ruckig::InputParameter<ruckig::DynamicDOFs>> cartesian_input_;
	std::unique_ptr<ruckig::OutputParameter<ruckig::DynamicDOFs>> cartesian_output_;

	std::vector<Eigen::Isometry3d> current_poses_;
	std::vector<Eigen::Quaterniond> start_quats_;
	std::vector<Eigen::Quaterniond> target_quats_;
	std::vector<Eigen::Quaterniond> current_quats_;
	std::vector<Eigen::Vector3d> rotation_axes_;
	std::vector<double> rotation_angles_;
};

} // namespace unistackbot_wbc_plugins

#endif // UNISTACKBOT_WBC_PLUGINS__MOTION_PLANNER_HPP_
