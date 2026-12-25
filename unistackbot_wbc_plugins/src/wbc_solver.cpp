#include "unistackbot_wbc_plugins/wbc_solver.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>

#include <Eigen/SVD>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial/explog.hpp>

namespace unistackbot_wbc_plugins
{
namespace
{

constexpr double kMinLimitSpan = 1.0e-6;
constexpr double kMaxValidDt = 0.1;

double brakingDistanceForVelocity(double vel, double max_acc, double max_jerk, double dt_s) noexcept
{
	if (vel <= 0.0)
	{
		return 0.0;
	}
	// 1-step hold latency + triangular/trapezoidal jerk-limited deceleration distance.
	double decel_dist = 0.0;
	if (max_jerk > 0.0)
	{
		const double t_ramp = max_acc / max_jerk;
		const double v_tri = max_acc * t_ramp;
		if (vel <= v_tri)
		{
			const double t_half = std::sqrt(vel / max_jerk);
			decel_dist = vel * t_half;
		}
		else
		{
			const double t_const = (vel - v_tri) / max_acc;
			decel_dist = 0.5 * vel * (2.0 * t_ramp + t_const);
		}
	}
	else
	{
		decel_dist = (vel * vel) / (2.0 * max_acc);
	}
	return vel * dt_s + decel_dist;
}

} // namespace

WbcSolver::WbcSolver(std::unique_ptr<QpSolver> qp_solver)
	: qp_solver_(qp_solver ? std::move(qp_solver) : createDefaultQpSolver())
{
}

double WbcSolver::smoothstep(double edge0, double edge1, double x) noexcept
{
	if (edge1 <= edge0)
	{
		return x >= edge1 ? 1.0 : 0.0;
	}
	const double t = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
	return t * t * (3.0 - 2.0 * t);
}

double WbcSolver::stoppingVelocityLimit(double distance, double max_vel, double max_acc, double max_jerk, double dt_s) noexcept
{
	if (distance <= 0.0 || max_vel <= 0.0 || max_acc <= 0.0 || dt_s <= 0.0)
	{
		return 0.0;
	}
	if (brakingDistanceForVelocity(max_vel, max_acc, max_jerk, dt_s) <= distance)
	{
		return max_vel;
	}
	double lo = 0.0;
	double hi = max_vel;
	for (int iter = 0; iter < 24; ++iter)
	{
		const double mid = 0.5 * (lo + hi);
		if (brakingDistanceForVelocity(mid, max_acc, max_jerk, dt_s) <= distance)
		{
			lo = mid;
		}
		else
		{
			hi = mid;
		}
	}
	return lo;
}

bool WbcSolver::configure(const WbcConfig & config, std::string & error_message)
{
	configured_ = false;
	dof_ = config.joint_names.size();

	if (config.urdf_path.empty())
	{
		error_message = "WbcConfig requires a non-empty urdf_path";
		return false;
	}
	if (!std::isfinite(config.dt_s) || config.dt_s <= 0.0 || config.dt_s > kMaxValidDt)
	{
		error_message = "WbcConfig dt_s must be in (0, 0.1]";
		return false;
	}
	if (dof_ == 0)
	{
		error_message = "WbcConfig requires at least one controlled joint";
		return false;
	}
	if (config.min_position.size() != dof_ || config.max_position.size() != dof_ || config.max_velocity.size() != dof_ ||
		config.max_acceleration.size() != dof_ || config.max_jerk.size() != dof_)
	{
		error_message = "joint limit arrays must match joint_names length";
		return false;
	}
	if (config.end_effectors.empty())
	{
		error_message = "WbcConfig requires at least one end effector";
		return false;
	}

	for (std::size_t i = 0; i < dof_; ++i)
	{
		if (!std::isfinite(config.min_position[i]) || !std::isfinite(config.max_position[i]) ||
			config.max_position[i] - config.min_position[i] <= kMinLimitSpan || !std::isfinite(config.max_velocity[i]) ||
			config.max_velocity[i] <= 0.0 || !std::isfinite(config.max_acceleration[i]) || config.max_acceleration[i] <= 0.0 ||
			!std::isfinite(config.max_jerk[i]) || config.max_jerk[i] <= 0.0)
		{
			error_message = "invalid joint limits for " + config.joint_names[i];
			return false;
		}
	}

	try
	{
		full_model_ = pinocchio::Model();
		pinocchio::urdf::buildModel(config.urdf_path, full_model_);
	}
	catch (const std::exception & err)
	{
		error_message = std::string("failed to load URDF with Pinocchio: ") + err.what();
		return false;
	}

	std::unordered_set<std::string> active_set;
	for (const auto & name : config.joint_names)
	{
		if (name.empty() || !active_set.insert(name).second)
		{
			error_message = "duplicate or empty joint name: " + name;
			return false;
		}
		if (!full_model_.existJointName(name))
		{
			error_message = "controlled joint not found in URDF: " + name;
			return false;
		}
	}

	// Lock every joint not in joint_names to build a morphology-blind reduced model.
	std::vector<pinocchio::JointIndex> locked_joint_ids;
	for (pinocchio::JointIndex jid = 1; jid < static_cast<pinocchio::JointIndex>(full_model_.njoints); ++jid)
	{
		const std::string & jname = full_model_.names[jid];
		if (active_set.find(jname) == active_set.end())
		{
			locked_joint_ids.push_back(jid);
		}
	}

	const Eigen::VectorXd q_ref = pinocchio::neutral(full_model_);
	if (locked_joint_ids.empty())
	{
		model_ = full_model_;
	}
	else
	{
		model_ = pinocchio::buildReducedModel(full_model_, locked_joint_ids, q_ref);
	}
	data_ = std::make_unique<pinocchio::Data>(model_);

	// Map external joint order <-> Pinocchio reduced model q/v indices.
	ext_to_pin_q_.assign(dof_, -1);
	ext_to_pin_v_.assign(dof_, -1);
	for (std::size_t i = 0; i < dof_; ++i)
	{
		if (!model_.existJointName(config.joint_names[i]))
		{
			error_message = "joint missing after model reduction: " + config.joint_names[i];
			return false;
		}
		const pinocchio::JointIndex jid = model_.getJointId(config.joint_names[i]);
		if (model_.nqs[jid] != 1 || model_.nvs[jid] != 1)
		{
			error_message = "only 1-DoF revolute/prismatic joints are supported: " + config.joint_names[i];
			return false;
		}
		ext_to_pin_q_[i] = model_.idx_qs[jid];
		ext_to_pin_v_[i] = model_.idx_vs[jid];
	}

	// Resolve end-effector frames.
	ee_frame_ids_.clear();
	ee_frame_ids_.reserve(config.end_effectors.size());
	for (const auto & ee : config.end_effectors)
	{
		if (ee.frame.empty() || !model_.existFrame(ee.frame))
		{
			error_message = "end-effector frame not found in URDF: " + ee.frame;
			return false;
		}
		if (!std::isfinite(ee.position_kp) || ee.position_kp < 0.0 || !std::isfinite(ee.orientation_kp) || ee.orientation_kp < 0.0 ||
			!std::isfinite(ee.position_weight) || ee.position_weight <= 0.0 || !std::isfinite(ee.orientation_weight) || ee.orientation_weight <= 0.0)
		{
			error_message = "invalid task gains/weights for end-effector: " + ee.frame;
			return false;
		}
		ee_frame_ids_.push_back(model_.getFrameId(ee.frame));
	}

	config_ = config;
	if (config_.home_position.size() != dof_)
	{
		config_.home_position.assign(dof_, 0.0);
		for (std::size_t i = 0; i < dof_; ++i)
		{
			config_.home_position[i] = std::clamp(0.0, config_.min_position[i], config_.max_position[i]);
		}
	}
	posture_weights_.resize(static_cast<Eigen::Index>(dof_));
	for (std::size_t i = 0; i < dof_; ++i)
	{
		const double w = (i < config_.posture_weights.size() && std::isfinite(config_.posture_weights[i]) && config_.posture_weights[i] >= 0.0)
			? config_.posture_weights[i]
			: 1.0;
		posture_weights_(static_cast<Eigen::Index>(i)) = w;
	}

	// Configure optional self-collision constraints on the reduced model.
	if (!collision_.configure(model_, ext_to_pin_v_, config_.collision, error_message))
	{
		return false;
	}

	// Preallocate all solver workspaces.
	const Eigen::Index n = static_cast<Eigen::Index>(dof_);
	const Eigen::Index k_ee = static_cast<Eigen::Index>(ee_frame_ids_.size());
	const std::size_t max_col = collision_.maxConstraints();
	const std::size_t max_eq = static_cast<std::size_t>(6 * k_ee);
	const std::size_t max_lin_cons = max_col + max_eq;

	QpSettings qp_settings{};
	qp_settings.max_iterations = 400;
	qp_settings.absolute_tolerance = 1.0e-6;
	qp_settings.relative_tolerance = 1.0e-6;
	qp_settings.enable_polish = true;
	if (!qp_solver_ || !qp_solver_->configure(dof_, max_lin_cons, qp_settings))
	{
		error_message = "failed to configure QP solver";
		return false;
	}

	q_pin_buf_ = pinocchio::neutral(model_);
	pin_jac_buf_.resize(6, model_.nv);
	ee_jac_buf_.resize(6, n);
	j_pos_all_.resize(3 * k_ee, n);
	j_rot_all_.resize(3 * k_ee, n);
	v_pos_des_all_.resize(3 * k_ee);
	v_rot_des_all_.resize(3 * k_ee);
	w_pos_all_.resize(3 * k_ee);
	w_rot_all_.resize(3 * k_ee);

	v_lower_.resize(n);
	v_upper_.resize(n);

	const Eigen::Index col_rows = static_cast<Eigen::Index>(std::max<std::size_t>(1, max_col));
	col_a_.resize(col_rows, n);
	col_lower_.resize(col_rows);
	col_upper_.resize(col_rows);
	col_hessian_.resize(n, n);
	col_gradient_.resize(n);

	const Eigen::Index lin_rows = static_cast<Eigen::Index>(std::max<std::size_t>(1, max_lin_cons));
	qp_hessian_.resize(n, n);
	qp_gradient_.resize(n);
	qp_a_.resize(lin_rows, n);
	qp_lower_.resize(lin_rows);
	qp_upper_.resize(lin_rows);

	dq_level1_.setZero(n);
	dq_level2_.setZero(n);
	dq_level3_.setZero(n);
	eq_rhs_pos_.resize(3 * k_ee);
	eq_rhs_rot_.resize(3 * k_ee);
	posture_target_vel_.resize(n);

	configured_ = true;
	return true;
}

void WbcSolver::reset(const Eigen::VectorXd & q_initial, const Eigen::VectorXd & dq_initial)
{
	if (!configured_)
	{
		return;
	}
	if (q_initial.size() == static_cast<Eigen::Index>(dof_) && q_initial.allFinite())
	{
		mapExternalToPinocchioQ(q_initial, q_pin_buf_);
		pinocchio::forwardKinematics(model_, *data_, q_pin_buf_);
		pinocchio::updateFramePlacements(model_, *data_);
	}
	if (dq_initial.size() == static_cast<Eigen::Index>(dof_) && dq_initial.allFinite())
	{
		dq_level1_.noalias() = dq_initial;
		dq_level2_.noalias() = dq_initial;
		dq_level3_.noalias() = dq_initial;
	}
	else
	{
		dq_level1_.setZero();
		dq_level2_.setZero();
		dq_level3_.setZero();
	}
}

void WbcSolver::mapExternalToPinocchioQ(const Eigen::VectorXd & q_external, Eigen::VectorXd & q_pin) const
{
	q_pin = pinocchio::neutral(model_);
	for (std::size_t i = 0; i < dof_; ++i)
	{
		q_pin(ext_to_pin_q_[i]) = q_external(static_cast<Eigen::Index>(i));
	}
}

bool WbcSolver::computeForwardKinematics(const Eigen::VectorXd & q_external, std::vector<Eigen::Isometry3d> & poses_out) const
{
	if (!configured_ || q_external.size() != static_cast<Eigen::Index>(dof_) || !q_external.allFinite())
	{
		return false;
	}
	mapExternalToPinocchioQ(q_external, q_pin_buf_);
	pinocchio::forwardKinematics(model_, *data_, q_pin_buf_);
	pinocchio::updateFramePlacements(model_, *data_);

	poses_out.resize(ee_frame_ids_.size());
	for (std::size_t k = 0; k < ee_frame_ids_.size(); ++k)
	{
		const auto & placement = data_->oMf[ee_frame_ids_[k]];
		poses_out[k].setIdentity();
		poses_out[k].translation() = placement.translation();
		poses_out[k].linear() = placement.rotation();
	}
	return true;
}

bool WbcSolver::computeGravityCompensation(const Eigen::VectorXd & q_external, Eigen::VectorXd & effort_out) const
{
	if (!configured_ || q_external.size() != static_cast<Eigen::Index>(dof_) || !q_external.allFinite())
	{
		return false;
	}
	mapExternalToPinocchioQ(q_external, q_pin_buf_);
	pinocchio::computeGeneralizedGravity(model_, *data_, q_pin_buf_);
	effort_out.resize(static_cast<Eigen::Index>(dof_));
	for (std::size_t i = 0; i < dof_; ++i)
	{
		effort_out(static_cast<Eigen::Index>(i)) = data_->g(ext_to_pin_v_[i]);
	}
	return true;
}

void WbcSolver::assembleFrameJacobian(pinocchio::FrameIndex frame_id, Eigen::MatrixXd & jac_ext_out) const
{
	pin_jac_buf_.setZero();
	pinocchio::getFrameJacobian(model_, *data_, frame_id, pinocchio::LOCAL_WORLD_ALIGNED, pin_jac_buf_);
	for (std::size_t col = 0; col < dof_; ++col)
	{
		jac_ext_out.col(static_cast<Eigen::Index>(col)).noalias() = pin_jac_buf_.col(ext_to_pin_v_[col]);
	}
}

void WbcSolver::computeVelocityBounds(const Eigen::VectorXd & q_current, const Eigen::VectorXd & dq_previous, double dt_s, Eigen::VectorXd & lower_out, Eigen::VectorXd & upper_out) const
{
	for (std::size_t i = 0; i < dof_; ++i)
	{
		const Eigen::Index idx = static_cast<Eigen::Index>(i);
		const double q = q_current(idx);
		const double dq_prev = dq_previous(idx);
		const double q_min = config_.min_position[i];
		const double q_max = config_.max_position[i];
		const double v_max = config_.max_velocity[i];
		const double a_max = config_.max_acceleration[i];
		const double j_max = config_.max_jerk[i];

		const double margin = std::min(config_.soft_limit_margin_rad, 0.25 * (q_max - q_min));
		const double dist_hi = std::max(0.0, (q_max - margin) - q);
		const double dist_lo = std::max(0.0, q - (q_min + margin));

		const double v_stop_hi = stoppingVelocityLimit(dist_hi, v_max, a_max, j_max, dt_s);
		const double v_stop_lo = stoppingVelocityLimit(dist_lo, v_max, a_max, j_max, dt_s);

		const double acc_hi = std::min(v_max, dq_prev + a_max * dt_s);
		const double acc_lo = std::max(-v_max, dq_prev - a_max * dt_s);

		double ub = std::min(acc_hi, v_stop_hi);
		double lb = std::max(acc_lo, -v_stop_lo);

		// If the joint is slightly past the soft margin, allow gentle recovery inward without inverting bounds.
		if (q > q_max - margin)
		{
			const double recover_v = std::min(v_max, std::max(0.0, (q - (q_max - margin)) / dt_s));
			ub = std::min(ub, 0.0);
			lb = std::min(lb, -std::min(recover_v, a_max * dt_s + std::abs(dq_prev)));
		}
		else if (q < q_min + margin)
		{
			const double recover_v = std::min(v_max, std::max(0.0, ((q_min + margin) - q) / dt_s));
			lb = std::max(lb, 0.0);
			ub = std::max(ub, std::min(recover_v, a_max * dt_s + std::abs(dq_prev)));
		}

		if (lb > ub)
		{
			const double mid = 0.5 * (lb + ub);
			lb = std::clamp(mid, -v_max, v_max);
			ub = lb;
		}
		lower_out(idx) = lb;
		upper_out(idx) = ub;
	}
}

bool WbcSolver::solveStep(const Eigen::VectorXd & q_current, const Eigen::VectorXd & dq_previous, const std::vector<EndEffectorCommand> & ee_commands, double dt_s, WbcStepOutput & output)
{
	output.solved = false;
	output.collision_violation = false;
	output.min_collision_distance_m = std::numeric_limits<double>::infinity();
	output.min_singular_value = 0.0;

	if (!configured_ || q_current.size() != static_cast<Eigen::Index>(dof_) || dq_previous.size() != static_cast<Eigen::Index>(dof_) ||
		!q_current.allFinite() || !dq_previous.allFinite() || ee_commands.size() != ee_frame_ids_.size() || !std::isfinite(dt_s) || dt_s <= 0.0 || dt_s > kMaxValidDt)
	{
		return false;
	}

	const Eigen::Index n = static_cast<Eigen::Index>(dof_);
	mapExternalToPinocchioQ(q_current, q_pin_buf_);
	pinocchio::computeJointJacobians(model_, *data_, q_pin_buf_);
	pinocchio::updateFramePlacements(model_, *data_);

	// Velocity box bounds with braking envelope.
	computeVelocityBounds(q_current, dq_previous, dt_s, v_lower_, v_upper_);

	// Evaluate collision constraints & smoothstep repulsion cost.
	col_hessian_.setZero();
	col_gradient_.setZero();
	const CollisionEvaluation col_eval = collision_.evaluate(model_, *data_, col_a_, col_lower_, col_upper_, col_hessian_, col_gradient_);
	output.min_collision_distance_m = col_eval.min_distance_m;
	output.collision_violation = col_eval.hard_violation;
	const Eigen::Index n_col = static_cast<Eigen::Index>(col_eval.active_inequalities);

	// Assemble active end-effector task Jacobians & desired twists.
	Eigen::Index active_pos_rows = 0;
	Eigen::Index active_rot_rows = 0;
	double min_sigma = std::numeric_limits<double>::infinity();

	for (std::size_t k = 0; k < ee_frame_ids_.size(); ++k)
	{
		if (!ee_commands[k].enabled)
		{
			continue;
		}
		const auto & task_cfg = config_.end_effectors[k];
		const auto & placement = data_->oMf[ee_frame_ids_[k]];

		assembleFrameJacobian(ee_frame_ids_[k], ee_jac_buf_);

		// Position error & desired linear velocity in world-aligned root frame.
		Eigen::Vector3d pos_err = ee_commands[k].pose.translation() - placement.translation();
		const double pos_norm = pos_err.norm();
		if (pos_norm > task_cfg.max_linear_error_m && pos_norm > 1.0e-12)
		{
			pos_err *= (task_cfg.max_linear_error_m / pos_norm);
		}
		const Eigen::Vector3d v_lin_des = task_cfg.position_kp * pos_err + ee_commands[k].linear_velocity_ff;

		// Orientation error via SO(3) log map in world-aligned root frame.
		const Eigen::Matrix3d rot_delta = placement.rotation().transpose() * ee_commands[k].pose.linear();
		Eigen::Vector3d rot_err = placement.rotation() * pinocchio::log3(rot_delta);
		const double rot_norm = rot_err.norm();
		if (rot_norm > task_cfg.max_angular_error_rad && rot_norm > 1.0e-12)
		{
			rot_err *= (task_cfg.max_angular_error_rad / rot_norm);
		}
		const Eigen::Vector3d v_ang_des = task_cfg.orientation_kp * rot_err + ee_commands[k].angular_velocity_ff;

		// Monitor translational manipulability via smallest singular value of 3 x n position Jacobian.
		Eigen::JacobiSVD<Eigen::Matrix<double, 3, Eigen::Dynamic>> svd(ee_jac_buf_.topRows<3>());
		const double sigma = svd.singularValues().size() >= 3 ? svd.singularValues()(2) : 0.0;
		min_sigma = std::min(min_sigma, sigma);

		j_pos_all_.middleRows(active_pos_rows, 3).noalias() = ee_jac_buf_.topRows<3>();
		v_pos_des_all_.segment<3>(active_pos_rows).noalias() = v_lin_des;
		w_pos_all_.segment<3>(active_pos_rows).setConstant(task_cfg.position_weight);
		active_pos_rows += 3;

		j_rot_all_.middleRows(active_rot_rows, 3).noalias() = ee_jac_buf_.bottomRows<3>();
		v_rot_des_all_.segment<3>(active_rot_rows).noalias() = v_ang_des;
		w_rot_all_.segment<3>(active_rot_rows).setConstant(task_cfg.orientation_weight);
		active_rot_rows += 3;
	}

	if (!std::isfinite(min_sigma))
	{
		min_sigma = config_.singularity_sigma_high;
	}
	output.min_singular_value = min_sigma;

	// Adaptive SVD singularity damping + velocity smoothing regularization.
	const double sing_blend = 1.0 - smoothstep(config_.singularity_sigma_low, config_.singularity_sigma_high, min_sigma);
	const double vel_damp = config_.velocity_damping_min + (config_.velocity_damping_max - config_.velocity_damping_min) * sing_blend;
	const double ori_damp_extra = config_.orientation_damping_gain * sing_blend;
	const double smooth_w = config_.velocity_smoothing_weight;

	auto addRegularizationAndCollision = [&](Eigen::MatrixXd & hessian, Eigen::VectorXd & grad, double extra_damp)
	{
		const double diag_reg = 2.0 * (vel_damp + extra_damp + smooth_w);
		hessian.diagonal().array() += diag_reg;
		grad.noalias() -= (2.0 * smooth_w) * dq_previous;
		hessian.noalias() += col_hessian_;
		grad.noalias() += col_gradient_;
	};

	auto fillCollisionConstraints = [&](Eigen::Index & row_count)
	{
		row_count = n_col;
		if (n_col > 0)
		{
			qp_a_.topRows(n_col).noalias() = col_a_.topRows(n_col);
			qp_lower_.head(n_col).noalias() = col_lower_.head(n_col);
			qp_upper_.head(n_col).noalias() = col_upper_.head(n_col);
			// Ensure each collision barrier row stays feasible within the current acceleration/velocity box.
			for (Eigen::Index r = 0; r < n_col; ++r)
			{
				double max_box_val = 0.0;
				for (Eigen::Index c = 0; c < n; ++c)
				{
					const double a_rc = qp_a_(r, c);
					max_box_val += (a_rc >= 0.0) ? (a_rc * v_upper_(c)) : (a_rc * v_lower_(c));
				}
				if (qp_lower_(r) > max_box_val - 1.0e-4)
				{
					qp_lower_(r) = max_box_val - 1.0e-4;
				}
			}
		}
	};

	// Posture desired velocity toward home_position.
	for (std::size_t i = 0; i < dof_; ++i)
	{
		const Eigen::Index idx = static_cast<Eigen::Index>(i);
		posture_target_vel_(idx) = std::clamp(config_.posture_kp * (config_.home_position[i] - q_current(idx)), -config_.max_posture_velocity, config_.max_posture_velocity);
	}

	Eigen::VectorXd dq_final(n);
	dq_final.setZero();

	if (!config_.use_hqp)
	{
		// Single-QP weighted mode.
		qp_hessian_.setZero();
		qp_gradient_.setZero();
		for (Eigen::Index r = 0; r < active_pos_rows; ++r)
		{
			const double w = w_pos_all_(r);
			qp_hessian_.noalias() += (2.0 * w) * (j_pos_all_.row(r).transpose() * j_pos_all_.row(r));
			qp_gradient_.noalias() -= (2.0 * w * v_pos_des_all_(r)) * j_pos_all_.row(r).transpose();
		}
		for (Eigen::Index r = 0; r < active_rot_rows; ++r)
		{
			const double w = w_rot_all_(r);
			qp_hessian_.noalias() += (2.0 * w) * (j_rot_all_.row(r).transpose() * j_rot_all_.row(r));
			qp_gradient_.noalias() -= (2.0 * w * v_rot_des_all_(r)) * j_rot_all_.row(r).transpose();
		}
		for (Eigen::Index i = 0; i < n; ++i)
		{
			const double w = config_.posture_weight * posture_weights_(i);
			qp_hessian_(i, i) += 2.0 * w;
			qp_gradient_(i) -= 2.0 * w * posture_target_vel_(i);
		}
		addRegularizationAndCollision(qp_hessian_, qp_gradient_, 0.0);

		Eigen::Index rows = 0;
		fillCollisionConstraints(rows);
		const Eigen::MatrixXd a_view = rows > 0 ? Eigen::MatrixXd(qp_a_.topRows(rows)) : Eigen::MatrixXd(0, n);
		const Eigen::VectorXd l_view = rows > 0 ? Eigen::VectorXd(qp_lower_.head(rows)) : Eigen::VectorXd(0);
		const Eigen::VectorXd u_view = rows > 0 ? Eigen::VectorXd(qp_upper_.head(rows)) : Eigen::VectorXd(0);
		const QpResult res = qp_solver_->solve(qp_hessian_, qp_gradient_, v_lower_, v_upper_, a_view, l_view, u_view, dq_final);
		if (res.status != QpStatus::kSolved && res.status != QpStatus::kMaxIterations)
		{
			return false;
		}
	}
	else
	{
		// Level 1: End-effector position tracking.
		qp_hessian_.setZero();
		qp_gradient_.setZero();
		for (Eigen::Index r = 0; r < active_pos_rows; ++r)
		{
			const double w = w_pos_all_(r);
			qp_hessian_.noalias() += (2.0 * w) * (j_pos_all_.row(r).transpose() * j_pos_all_.row(r));
			qp_gradient_.noalias() -= (2.0 * w * v_pos_des_all_(r)) * j_pos_all_.row(r).transpose();
		}
		addRegularizationAndCollision(qp_hessian_, qp_gradient_, 0.0);

		Eigen::Index rows_l1 = 0;
		fillCollisionConstraints(rows_l1);
		const Eigen::MatrixXd a_l1 = rows_l1 > 0 ? Eigen::MatrixXd(qp_a_.topRows(rows_l1)) : Eigen::MatrixXd(0, n);
		const Eigen::VectorXd l_l1 = rows_l1 > 0 ? Eigen::VectorXd(qp_lower_.head(rows_l1)) : Eigen::VectorXd(0);
		const Eigen::VectorXd u_l1 = rows_l1 > 0 ? Eigen::VectorXd(qp_upper_.head(rows_l1)) : Eigen::VectorXd(0);
		const QpResult res1 = qp_solver_->solve(qp_hessian_, qp_gradient_, v_lower_, v_upper_, a_l1, l_l1, u_l1, dq_level1_);
		if (res1.status != QpStatus::kSolved && res1.status != QpStatus::kMaxIterations)
		{
			return false;
		}
		dq_final.noalias() = dq_level1_;

		// Level 2: End-effector orientation tracking in the null space of Level 1.
		bool level2_ok = false;
		if (active_rot_rows > 0)
		{
			qp_hessian_.setZero();
			qp_gradient_.setZero();
			for (Eigen::Index r = 0; r < active_rot_rows; ++r)
			{
				const double w = w_rot_all_(r);
				qp_hessian_.noalias() += (2.0 * w) * (j_rot_all_.row(r).transpose() * j_rot_all_.row(r));
				qp_gradient_.noalias() -= (2.0 * w * v_rot_des_all_(r)) * j_rot_all_.row(r).transpose();
			}
			addRegularizationAndCollision(qp_hessian_, qp_gradient_, ori_damp_extra);

			Eigen::Index rows_l2 = 0;
			fillCollisionConstraints(rows_l2);
			if (active_pos_rows > 0)
			{
				eq_rhs_pos_.head(active_pos_rows).noalias() = j_pos_all_.topRows(active_pos_rows) * dq_level1_;
				qp_a_.middleRows(rows_l2, active_pos_rows).noalias() = j_pos_all_.topRows(active_pos_rows);
				qp_lower_.segment(rows_l2, active_pos_rows).array() = eq_rhs_pos_.head(active_pos_rows).array() - config_.hqp_equality_slack;
				qp_upper_.segment(rows_l2, active_pos_rows).array() = eq_rhs_pos_.head(active_pos_rows).array() + config_.hqp_equality_slack;
				rows_l2 += active_pos_rows;
			}
			const Eigen::MatrixXd a_l2 = rows_l2 > 0 ? Eigen::MatrixXd(qp_a_.topRows(rows_l2)) : Eigen::MatrixXd(0, n);
			const Eigen::VectorXd l_l2 = rows_l2 > 0 ? Eigen::VectorXd(qp_lower_.head(rows_l2)) : Eigen::VectorXd(0);
			const Eigen::VectorXd u_l2 = rows_l2 > 0 ? Eigen::VectorXd(qp_upper_.head(rows_l2)) : Eigen::VectorXd(0);
			const QpResult res2 = qp_solver_->solve(qp_hessian_, qp_gradient_, v_lower_, v_upper_, a_l2, l_l2, u_l2, dq_level2_);
			if (res2.status == QpStatus::kSolved || res2.status == QpStatus::kMaxIterations)
			{
				dq_final.noalias() = dq_level2_;
				level2_ok = true;
			}
		}

		// Level 3: Null-space posture regularization preserving Levels 1 and 2.
		if (config_.posture_weight > 0.0)
		{
			qp_hessian_.setZero();
			qp_gradient_.setZero();
			for (Eigen::Index i = 0; i < n; ++i)
			{
				const double w = config_.posture_weight * posture_weights_(i);
				qp_hessian_(i, i) += 2.0 * w;
				qp_gradient_(i) -= 2.0 * w * posture_target_vel_(i);
			}
			addRegularizationAndCollision(qp_hessian_, qp_gradient_, 0.0);

			Eigen::Index rows_l3 = 0;
			fillCollisionConstraints(rows_l3);
			if (active_pos_rows > 0)
			{
				eq_rhs_pos_.head(active_pos_rows).noalias() = j_pos_all_.topRows(active_pos_rows) * dq_final;
				qp_a_.middleRows(rows_l3, active_pos_rows).noalias() = j_pos_all_.topRows(active_pos_rows);
				qp_lower_.segment(rows_l3, active_pos_rows).array() = eq_rhs_pos_.head(active_pos_rows).array() - config_.hqp_equality_slack;
				qp_upper_.segment(rows_l3, active_pos_rows).array() = eq_rhs_pos_.head(active_pos_rows).array() + config_.hqp_equality_slack;
				rows_l3 += active_pos_rows;
			}
			if (level2_ok && active_rot_rows > 0)
			{
				eq_rhs_rot_.head(active_rot_rows).noalias() = j_rot_all_.topRows(active_rot_rows) * dq_final;
				qp_a_.middleRows(rows_l3, active_rot_rows).noalias() = j_rot_all_.topRows(active_rot_rows);
				qp_lower_.segment(rows_l3, active_rot_rows).array() = eq_rhs_rot_.head(active_rot_rows).array() - config_.hqp_equality_slack;
				qp_upper_.segment(rows_l3, active_rot_rows).array() = eq_rhs_rot_.head(active_rot_rows).array() + config_.hqp_equality_slack;
				rows_l3 += active_rot_rows;
			}
			const Eigen::MatrixXd a_l3 = rows_l3 > 0 ? Eigen::MatrixXd(qp_a_.topRows(rows_l3)) : Eigen::MatrixXd(0, n);
			const Eigen::VectorXd l_l3 = rows_l3 > 0 ? Eigen::VectorXd(qp_lower_.head(rows_l3)) : Eigen::VectorXd(0);
			const Eigen::VectorXd u_l3 = rows_l3 > 0 ? Eigen::VectorXd(qp_upper_.head(rows_l3)) : Eigen::VectorXd(0);
			const QpResult res3 = qp_solver_->solve(qp_hessian_, qp_gradient_, v_lower_, v_upper_, a_l3, l_l3, u_l3, dq_level3_);
			if (res3.status == QpStatus::kSolved || res3.status == QpStatus::kMaxIterations)
			{
				dq_final.noalias() = dq_level3_;
			}
		}
	}

	if (!dq_final.allFinite())
	{
		return false;
	}

	output.dq_cmd.resize(n);
	output.q_next.resize(n);
	output.ddq_cmd.resize(n);
	for (std::size_t i = 0; i < dof_; ++i)
	{
		const Eigen::Index idx = static_cast<Eigen::Index>(i);
		const double dq_clamped = std::clamp(dq_final(idx), -config_.max_velocity[i], config_.max_velocity[i]);
		const double q_next = std::clamp(q_current(idx) + dq_clamped * dt_s, config_.min_position[i], config_.max_position[i]);
		output.dq_cmd(idx) = dq_clamped;
		output.q_next(idx) = q_next;
		output.ddq_cmd(idx) = (dq_clamped - dq_previous(idx)) / dt_s;
	}

	if (config_.gravity_feedforward)
	{
		computeGravityCompensation(output.q_next, output.gravity_effort);
	}
	else
	{
		output.gravity_effort.resize(0);
	}

	output.solved = true;
	return true;
}

} // namespace unistackbot_wbc_plugins
