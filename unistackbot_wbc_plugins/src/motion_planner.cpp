#include "unistackbot_wbc_plugins/motion_planner.hpp"

#include <algorithm>
#include <cmath>

namespace unistackbot_wbc_plugins
{
namespace
{

constexpr double kMinAngleEps = 1.0e-9;
constexpr double kStopPositionTol = 1.0e-6;

std::vector<double> scaledLimits(const std::vector<double> & base, double scale)
{
	std::vector<double> out(base.size(), 0.0);
	for (std::size_t i = 0; i < base.size(); ++i)
	{
		out[i] = base[i] * scale;
	}
	return out;
}

Eigen::Quaterniond normalizedShortestTarget(const Eigen::Quaterniond & start, const Eigen::Quaterniond & target) noexcept
{
	Eigen::Quaterniond q_target = target.normalized();
	if (start.dot(q_target) < 0.0)
	{
		q_target.coeffs() = -q_target.coeffs();
	}
	return q_target;
}

} // namespace

bool MotionPlanner::configure(const WbcConfig & config, std::string & error_message)
{
	configured_ = false;
	dof_ = config.joint_names.size();
	ee_count_ = config.end_effectors.size();

	if (dof_ == 0 || ee_count_ == 0 || !std::isfinite(config.dt_s) || config.dt_s <= 0.0)
	{
		error_message = "MotionPlanner requires positive dt_s, joints, and end effectors";
		return false;
	}
	for (const auto & ee : config.end_effectors)
	{
		if (!std::isfinite(ee.max_linear_velocity_m_s) || ee.max_linear_velocity_m_s <= 0.0 ||
			!std::isfinite(ee.max_linear_acceleration_m_s2) || ee.max_linear_acceleration_m_s2 <= 0.0 ||
			!std::isfinite(ee.max_linear_jerk_m_s3) || ee.max_linear_jerk_m_s3 <= 0.0 ||
			!std::isfinite(ee.max_angular_velocity_rad_s) || ee.max_angular_velocity_rad_s <= 0.0 ||
			!std::isfinite(ee.max_angular_acceleration_rad_s2) || ee.max_angular_acceleration_rad_s2 <= 0.0 ||
			!std::isfinite(ee.max_angular_jerk_rad_s3) || ee.max_angular_jerk_rad_s3 <= 0.0)
		{
			error_message = "invalid Cartesian OTG limits for end effector: " + ee.frame;
			return false;
		}
	}

	config_ = config;
	joint_otg_ = std::make_unique<ruckig::Ruckig<ruckig::DynamicDOFs>>(dof_, config_.dt_s);
	joint_input_ = std::make_unique<ruckig::InputParameter<ruckig::DynamicDOFs>>(dof_);
	joint_output_ = std::make_unique<ruckig::OutputParameter<ruckig::DynamicDOFs>>(dof_);

	const std::size_t cart_dofs = 4 * ee_count_;
	cartesian_otg_ = std::make_unique<ruckig::Ruckig<ruckig::DynamicDOFs>>(cart_dofs, config_.dt_s);
	cartesian_input_ = std::make_unique<ruckig::InputParameter<ruckig::DynamicDOFs>>(cart_dofs);
	cartesian_output_ = std::make_unique<ruckig::OutputParameter<ruckig::DynamicDOFs>>(cart_dofs);

	current_poses_.assign(ee_count_, Eigen::Isometry3d::Identity());
	start_quats_.assign(ee_count_, Eigen::Quaterniond::Identity());
	target_quats_.assign(ee_count_, Eigen::Quaterniond::Identity());
	current_quats_.assign(ee_count_, Eigen::Quaterniond::Identity());
	rotation_axes_.assign(ee_count_, Eigen::Vector3d::UnitZ());
	rotation_angles_.assign(ee_count_, 0.0);

	configured_ = true;
	return true;
}

void MotionPlanner::resetJoint(const Eigen::VectorXd & q, const Eigen::VectorXd & dq, const Eigen::VectorXd & ddq)
{
	if (!configured_ || q.size() != static_cast<Eigen::Index>(dof_))
	{
		return;
	}
	joint_input_->control_interface = ruckig::ControlInterface::Position;
	joint_input_->synchronization = ruckig::Synchronization::Time;
	joint_input_->minimum_duration.reset();
	joint_input_->max_velocity = config_.max_velocity;
	joint_input_->max_acceleration = config_.max_acceleration;
	joint_input_->max_jerk = config_.max_jerk;

	for (std::size_t i = 0; i < dof_; ++i)
	{
		const Eigen::Index idx = static_cast<Eigen::Index>(i);
		const double qi = std::clamp(q(idx), config_.min_position[i], config_.max_position[i]);
		const double dqi = (dq.size() == static_cast<Eigen::Index>(dof_) && std::isfinite(dq(idx))) ? dq(idx) : 0.0;
		const double ddqi = (ddq.size() == static_cast<Eigen::Index>(dof_) && std::isfinite(ddq(idx))) ? ddq(idx) : 0.0;
		joint_input_->current_position[i] = qi;
		joint_input_->current_velocity[i] = dqi;
		joint_input_->current_acceleration[i] = ddqi;
		joint_input_->target_position[i] = qi;
		joint_input_->target_velocity[i] = 0.0;
		joint_input_->target_acceleration[i] = 0.0;
	}
}

void MotionPlanner::resetCartesian(const std::vector<Eigen::Isometry3d> & poses)
{
	if (!configured_ || poses.size() != ee_count_)
	{
		return;
	}
	cartesian_input_->control_interface = ruckig::ControlInterface::Position;
	cartesian_input_->synchronization = ruckig::Synchronization::Time;
	cartesian_input_->minimum_duration.reset();

	for (std::size_t k = 0; k < ee_count_; ++k)
	{
		current_poses_[k] = poses[k];
		const Eigen::Quaterniond quat(poses[k].linear());
		const Eigen::Quaterniond norm_q = quat.normalized();
		start_quats_[k] = norm_q;
		target_quats_[k] = norm_q;
		current_quats_[k] = norm_q;
		rotation_axes_[k] = Eigen::Vector3d::UnitZ();
		rotation_angles_[k] = 0.0;

		const std::size_t base = 3 * k;
		const std::size_t rot_idx = 3 * ee_count_ + k;
		const auto & ee = config_.end_effectors[k];
		for (int axis = 0; axis < 3; ++axis)
		{
			cartesian_input_->current_position[base + axis] = poses[k].translation()(axis);
			cartesian_input_->current_velocity[base + axis] = 0.0;
			cartesian_input_->current_acceleration[base + axis] = 0.0;
			cartesian_input_->target_position[base + axis] = poses[k].translation()(axis);
			cartesian_input_->target_velocity[base + axis] = 0.0;
			cartesian_input_->target_acceleration[base + axis] = 0.0;
			cartesian_input_->max_velocity[base + axis] = ee.max_linear_velocity_m_s;
			cartesian_input_->max_acceleration[base + axis] = ee.max_linear_acceleration_m_s2;
			cartesian_input_->max_jerk[base + axis] = ee.max_linear_jerk_m_s3;
		}
		cartesian_input_->current_position[rot_idx] = 0.0;
		cartesian_input_->current_velocity[rot_idx] = 0.0;
		cartesian_input_->current_acceleration[rot_idx] = 0.0;
		cartesian_input_->target_position[rot_idx] = 0.0;
		cartesian_input_->target_velocity[rot_idx] = 0.0;
		cartesian_input_->target_acceleration[rot_idx] = 0.0;
		cartesian_input_->max_velocity[rot_idx] = ee.max_angular_velocity_rad_s;
		cartesian_input_->max_acceleration[rot_idx] = ee.max_angular_acceleration_rad_s2;
		cartesian_input_->max_jerk[rot_idx] = ee.max_angular_jerk_rad_s3;
	}
}

bool MotionPlanner::setJointTarget(const Eigen::VectorXd & target_q, double speed_rate, double min_duration_s, std::string & error_message)
{
	if (!configured_ || target_q.size() != static_cast<Eigen::Index>(dof_) || !target_q.allFinite() || !std::isfinite(speed_rate) || speed_rate <= 0.0)
	{
		error_message = "invalid joint target or speed_rate";
		return false;
	}
	if (!std::isfinite(min_duration_s) || min_duration_s < 0.0)
	{
		error_message = "invalid minimum duration";
		return false;
	}

	for (std::size_t i = 0; i < dof_; ++i)
	{
		const double q = target_q(static_cast<Eigen::Index>(i));
		if (q < config_.min_position[i] - kStopPositionTol || q > config_.max_position[i] + kStopPositionTol)
		{
			error_message = "joint target out of limits for " + config_.joint_names[i];
			return false;
		}
	}

	const double scale = std::clamp(speed_rate, 0.01, 1.0);
	joint_input_->control_interface = ruckig::ControlInterface::Position;
	joint_input_->synchronization = ruckig::Synchronization::Time;
	joint_input_->max_velocity = scaledLimits(config_.max_velocity, scale);
	joint_input_->max_acceleration = scaledLimits(config_.max_acceleration, scale);
	joint_input_->max_jerk = scaledLimits(config_.max_jerk, scale);

	if (min_duration_s > 0.0)
	{
		joint_input_->minimum_duration = min_duration_s;
	}
	else
	{
		joint_input_->minimum_duration.reset();
	}

	for (std::size_t i = 0; i < dof_; ++i)
	{
		joint_input_->target_position[i] = std::clamp(target_q(static_cast<Eigen::Index>(i)), config_.min_position[i], config_.max_position[i]);
		joint_input_->target_velocity[i] = 0.0;
		joint_input_->target_acceleration[i] = 0.0;
	}
	return true;
}

bool MotionPlanner::startJointBrake(const Eigen::VectorXd & q, const Eigen::VectorXd & dq, const Eigen::VectorXd & ddq, std::string & error_message)
{
	if (!configured_ || q.size() != static_cast<Eigen::Index>(dof_) || dq.size() != static_cast<Eigen::Index>(dof_) ||
		ddq.size() != static_cast<Eigen::Index>(dof_) || !q.allFinite() || !dq.allFinite() || !ddq.allFinite())
	{
		error_message = "invalid state for joint braking";
		return false;
	}

	resetJoint(q, dq, ddq);
	joint_input_->control_interface = ruckig::ControlInterface::Velocity;
	joint_input_->synchronization = ruckig::Synchronization::None;
	joint_input_->minimum_duration.reset();
	joint_input_->max_velocity = config_.max_velocity;
	joint_input_->max_acceleration = config_.max_acceleration;
	joint_input_->max_jerk = config_.max_jerk;

	for (std::size_t i = 0; i < dof_; ++i)
	{
		joint_input_->target_velocity[i] = 0.0;
		joint_input_->target_acceleration[i] = 0.0;
	}

	ruckig::Trajectory<ruckig::DynamicDOFs> traj(dof_);
	const auto res = joint_otg_->calculate(*joint_input_, traj);
	if (static_cast<int>(res) < 0)
	{
		error_message = "Ruckig velocity brake calculation failed";
		return false;
	}
	return true;
}

bool MotionPlanner::stepJoint(JointTrajectorySample & sample)
{
	if (!configured_)
	{
		return false;
	}
	const auto res = joint_otg_->update(*joint_input_, *joint_output_);
	if (static_cast<int>(res) < 0)
	{
		return false;
	}

	sample.q.resize(static_cast<Eigen::Index>(dof_));
	sample.dq.resize(static_cast<Eigen::Index>(dof_));
	sample.ddq.resize(static_cast<Eigen::Index>(dof_));
	for (std::size_t i = 0; i < dof_; ++i)
	{
		const Eigen::Index idx = static_cast<Eigen::Index>(i);
		sample.q(idx) = std::clamp(joint_output_->new_position[i], config_.min_position[i], config_.max_position[i]);
		sample.dq(idx) = joint_output_->new_velocity[i];
		sample.ddq(idx) = joint_output_->new_acceleration[i];
	}
	joint_output_->pass_to_input(*joint_input_);
	sample.finished = (res == ruckig::Result::Finished);
	return true;
}

bool MotionPlanner::setCartesianTargets(const std::vector<Eigen::Isometry3d> & target_poses, double speed_rate, double min_duration_s, std::string & error_message)
{
	if (!configured_ || target_poses.size() != ee_count_ || !std::isfinite(speed_rate) || speed_rate <= 0.0 ||
		!std::isfinite(min_duration_s) || min_duration_s < 0.0)
	{
		error_message = "invalid Cartesian targets or speed_rate";
		return false;
	}

	const double scale = std::clamp(speed_rate, 0.01, 1.0);
	cartesian_input_->control_interface = ruckig::ControlInterface::Position;
	cartesian_input_->synchronization = ruckig::Synchronization::Time;
	if (min_duration_s > 0.0)
	{
		cartesian_input_->minimum_duration = min_duration_s;
	}
	else
	{
		cartesian_input_->minimum_duration.reset();
	}

	for (std::size_t k = 0; k < ee_count_; ++k)
	{
		if (!target_poses[k].translation().allFinite() || !target_poses[k].linear().allFinite())
		{
			error_message = "non-finite target pose for end effector " + config_.end_effectors[k].frame;
			return false;
		}
		const std::size_t base = 3 * k;
		const std::size_t rot_idx = 3 * ee_count_ + k;
		const auto & ee = config_.end_effectors[k];

		for (int axis = 0; axis < 3; ++axis)
		{
			cartesian_input_->max_velocity[base + axis] = ee.max_linear_velocity_m_s * scale;
			cartesian_input_->max_acceleration[base + axis] = ee.max_linear_acceleration_m_s2 * scale;
			cartesian_input_->max_jerk[base + axis] = ee.max_linear_jerk_m_s3 * scale;
			cartesian_input_->target_position[base + axis] = target_poses[k].translation()(axis);
			cartesian_input_->target_velocity[base + axis] = 0.0;
			cartesian_input_->target_acceleration[base + axis] = 0.0;
		}

		// Geodesic rotation progress virtual DoF synchronized with translation.
		start_quats_[k] = current_quats_[k].normalized();
		target_quats_[k] = normalizedShortestTarget(start_quats_[k], Eigen::Quaterniond(target_poses[k].linear()));
		const double dot_abs = std::clamp(std::abs(start_quats_[k].dot(target_quats_[k])), 0.0, 1.0);
		const double theta = 2.0 * std::acos(dot_abs);
		rotation_angles_[k] = theta;

		const Eigen::Quaterniond q_delta = target_quats_[k] * start_quats_[k].conjugate();
		const Eigen::AngleAxisd aa(q_delta);
		if (theta > kMinAngleEps && aa.axis().allFinite() && aa.axis().norm() > 0.5)
		{
			rotation_axes_[k] = aa.axis().normalized();
		}
		else
		{
			rotation_axes_[k] = Eigen::Vector3d::UnitZ();
		}

		cartesian_input_->max_velocity[rot_idx] = ee.max_angular_velocity_rad_s * scale;
		cartesian_input_->max_acceleration[rot_idx] = ee.max_angular_acceleration_rad_s2 * scale;
		cartesian_input_->max_jerk[rot_idx] = ee.max_angular_jerk_rad_s3 * scale;
		cartesian_input_->current_position[rot_idx] = 0.0;
		cartesian_input_->current_velocity[rot_idx] = 0.0;
		cartesian_input_->current_acceleration[rot_idx] = 0.0;
		cartesian_input_->target_position[rot_idx] = theta;
		cartesian_input_->target_velocity[rot_idx] = 0.0;
		cartesian_input_->target_acceleration[rot_idx] = 0.0;
	}
	return true;
}

bool MotionPlanner::stepCartesian(std::vector<EndEffectorCommand> & commands_out, bool & finished_out)
{
	finished_out = false;
	if (!configured_)
	{
		return false;
	}

	const auto res = cartesian_otg_->update(*cartesian_input_, *cartesian_output_);
	if (static_cast<int>(res) < 0)
	{
		return false;
	}
	finished_out = (res == ruckig::Result::Finished);
	cartesian_output_->pass_to_input(*cartesian_input_);

	commands_out.resize(ee_count_);
	for (std::size_t k = 0; k < ee_count_; ++k)
	{
		const std::size_t base = 3 * k;
		const std::size_t rot_idx = 3 * ee_count_ + k;
		auto & cmd = commands_out[k];
		cmd.enabled = true;
		cmd.pose.setIdentity();

		if (finished_out)
		{
			cmd.pose.translation() = Eigen::Vector3d(
				cartesian_input_->target_position[base + 0], cartesian_input_->target_position[base + 1], cartesian_input_->target_position[base + 2]);
			current_quats_[k] = target_quats_[k];
			cmd.linear_velocity_ff.setZero();
			cmd.angular_velocity_ff.setZero();
		}
		else
		{
			cmd.pose.translation() = Eigen::Vector3d(
				cartesian_output_->new_position[base + 0], cartesian_output_->new_position[base + 1], cartesian_output_->new_position[base + 2]);
			cmd.linear_velocity_ff = Eigen::Vector3d(
				cartesian_output_->new_velocity[base + 0], cartesian_output_->new_velocity[base + 1], cartesian_output_->new_velocity[base + 2]);
			const double s = (rotation_angles_[k] > kMinAngleEps) ? std::clamp(cartesian_output_->new_position[rot_idx] / rotation_angles_[k], 0.0, 1.0) : 1.0;
			current_quats_[k] = start_quats_[k].slerp(s, target_quats_[k]).normalized();
			cmd.angular_velocity_ff = rotation_axes_[k] * cartesian_output_->new_velocity[rot_idx];
		}

		cmd.pose.linear() = current_quats_[k].toRotationMatrix();
		current_poses_[k] = cmd.pose;
	}
	return true;
}

} // namespace unistackbot_wbc_plugins
