#include "unistackbot_wbc_plugins/collision_constraints.hpp"
#include "unistackbot_wbc_plugins/qp_solver.hpp"
#include "unistackbot_wbc_plugins/wbc_solver.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>

namespace unistackbot_wbc_plugins
{
namespace
{

constexpr double kMinDirectionNorm = 1.0e-6;

bool matchesPair(const std::string & g1, const std::string & g2, const std::vector<CollisionPairSpec> & pairs)
{
	for (const auto & pair : pairs)
	{
		if ((pair.group_a == g1 && pair.group_b == g2) || (pair.group_a == g2 && pair.group_b == g1))
		{
			return true;
		}
	}
	return false;
}

} // namespace

void CollisionConstraints::reset()
{
	enabled_ = false;
	dof_ = 0;
	spheres_.clear();
	planes_.clear();
	sphere_pairs_.clear();
	plane_pairs_.clear();
}

bool CollisionConstraints::configure(
	const pinocchio::Model & model, const std::vector<int> & external_to_pinocchio_v, const CollisionConfig & config, std::string & error_message)
{
	reset();
	config_ = config;
	external_to_pin_v_ = external_to_pinocchio_v;
	dof_ = external_to_pinocchio_v.size();

	if (!config.enabled)
	{
		return true;
	}
	if (dof_ == 0)
	{
		error_message = "collision constraints require non-zero DoF";
		return false;
	}
	if (!std::isfinite(config.safety_distance_m) || !std::isfinite(config.influence_distance_m) || !std::isfinite(config.hard_stop_distance_m) ||
		!std::isfinite(config.barrier_gain) || !std::isfinite(config.repulsion_weight) || !std::isfinite(config.max_repulsion_velocity) ||
		config.safety_distance_m <= 0.0 || config.influence_distance_m <= config.safety_distance_m || config.hard_stop_distance_m < 0.0 ||
		config.barrier_gain <= 0.0 || config.repulsion_weight < 0.0 || config.max_repulsion_velocity < 0.0)
	{
		error_message = "invalid collision distance or gain parameters";
		return false;
	}

	spheres_.reserve(config.spheres.size());
	for (const auto & spec : config.spheres)
	{
		if (spec.frame.empty() || spec.group.empty() || !std::isfinite(spec.radius_m) || spec.radius_m <= 0.0 || !spec.offset.allFinite())
		{
			error_message = "invalid collision sphere specification: " + spec.name;
			return false;
		}
		if (!model.existFrame(spec.frame))
		{
			error_message = "collision sphere frame not found in URDF: " + spec.frame;
			return false;
		}
		ResolvedSphere resolved;
		resolved.name = spec.name;
		resolved.group = spec.group;
		resolved.frame_id = model.getFrameId(spec.frame);
		resolved.local_offset = spec.offset;
		resolved.radius_m = spec.radius_m;
		spheres_.push_back(std::move(resolved));
	}

	planes_.reserve(config.planes.size());
	for (const auto & spec : config.planes)
	{
		const double norm = spec.normal.norm();
		if (spec.frame.empty() || spec.group.empty() || !std::isfinite(spec.offset_m) || !spec.normal.allFinite() || norm < kMinDirectionNorm)
		{
			error_message = "invalid collision plane specification: " + spec.name;
			return false;
		}
		if (!model.existFrame(spec.frame))
		{
			error_message = "collision plane frame not found in URDF: " + spec.frame;
			return false;
		}
		ResolvedPlane resolved;
		resolved.name = spec.name;
		resolved.group = spec.group;
		resolved.frame_id = model.getFrameId(spec.frame);
		resolved.local_normal = spec.normal / norm;
		resolved.offset_m = spec.offset_m;
		planes_.push_back(std::move(resolved));
	}

	for (std::size_t i = 0; i < spheres_.size(); ++i)
	{
		for (std::size_t j = i + 1; j < spheres_.size(); ++j)
		{
			if (matchesPair(spheres_[i].group, spheres_[j].group, config.checked_pairs))
			{
				sphere_pairs_.push_back({i, j});
			}
		}
	}

	for (std::size_t i = 0; i < spheres_.size(); ++i)
	{
		for (std::size_t p = 0; p < planes_.size(); ++p)
		{
			if (matchesPair(spheres_[i].group, planes_[p].group, config.checked_pairs))
			{
				plane_pairs_.push_back({i, p});
			}
		}
	}

	const Eigen::Index nv = static_cast<Eigen::Index>(model.nv);
	const Eigen::Index ext_n = static_cast<Eigen::Index>(dof_);
	frame_jac_a_.resize(6, nv);
	frame_jac_b_.resize(6, nv);
	point_jac_a_.resize(3, ext_n);
	point_jac_b_.resize(3, ext_n);
	dist_jac_.resize(ext_n);

	enabled_ = !sphere_pairs_.empty() || !plane_pairs_.empty();
	return true;
}

void CollisionConstraints::fillPointJacobian(
	const pinocchio::Model & model, pinocchio::Data & data, pinocchio::FrameIndex frame_id, const Eigen::Vector3d & world_lever_arm, Eigen::MatrixXd & jacobian_out) const
{
	frame_jac_a_.setZero();
	pinocchio::getFrameJacobian(model, data, frame_id, pinocchio::LOCAL_WORLD_ALIGNED, frame_jac_a_);
	const Eigen::Index ext_n = static_cast<Eigen::Index>(dof_);
	for (Eigen::Index col = 0; col < ext_n; ++col)
	{
		const int pin_v = external_to_pin_v_[static_cast<std::size_t>(col)];
		const Eigen::Vector3d lin = frame_jac_a_.block<3, 1>(0, pin_v);
		const Eigen::Vector3d ang = frame_jac_a_.block<3, 1>(3, pin_v);
		// v_point = v_origin + omega x r_world
		jacobian_out.col(col).noalias() = lin + ang.cross(world_lever_arm);
	}
}

CollisionEvaluation CollisionConstraints::evaluate(
	const pinocchio::Model & model, pinocchio::Data & data, Eigen::MatrixXd & constraint_a, Eigen::VectorXd & constraint_lower, Eigen::VectorXd & constraint_upper, Eigen::MatrixXd & hessian_accum,
	Eigen::VectorXd & gradient_accum) const
{
	CollisionEvaluation eval{};
	eval.min_distance_m = std::numeric_limits<double>::infinity();
	if (!enabled_)
	{
		return eval;
	}

	const Eigen::Index ext_n = static_cast<Eigen::Index>(dof_);
	Eigen::Index row = 0;

	auto addConstraintRow = [&](double distance, const Eigen::RowVectorXd & grad)
	{
		eval.min_distance_m = std::min(eval.min_distance_m, distance);
		if (distance < config_.hard_stop_distance_m)
		{
			eval.hard_violation = true;
		}
		if (distance >= config_.influence_distance_m)
		{
			return;
		}
		const double grad_norm = grad.norm();
		if (grad_norm < kMinDirectionNorm)
		{
			return;
		}
		// Control barrier inequality: grad * dq >= -gamma * (d - d_safe).
		if (row < constraint_a.rows())
		{
			constraint_a.row(row).noalias() = grad;
			constraint_lower(row) = -config_.barrier_gain * (distance - config_.safety_distance_m);
			constraint_upper(row) = kQpInfinity;
			++row;
		}
		// Smoothstep quadratic repulsion cost inside influence distance.
		if (config_.repulsion_weight > 0.0 && config_.max_repulsion_velocity > 0.0)
		{
			const double blend = 1.0 - WbcSolver::smoothstep(config_.safety_distance_m, config_.influence_distance_m, distance);
			if (blend > 0.0)
			{
				const double weight = config_.repulsion_weight * blend;
				const double desired_sep_vel = config_.max_repulsion_velocity * blend;
				hessian_accum.topLeftCorner(ext_n, ext_n).noalias() += (2.0 * weight) * (grad.transpose() * grad);
				gradient_accum.head(ext_n).noalias() -= (2.0 * weight * desired_sep_vel) * grad.transpose();
			}
		}
	};

	for (const auto & pair : sphere_pairs_)
	{
		const auto & sa = spheres_[pair.first];
		const auto & sb = spheres_[pair.second];
		const auto & placement_a = data.oMf[sa.frame_id];
		const auto & placement_b = data.oMf[sb.frame_id];

		const Eigen::Vector3d lever_a = placement_a.rotation() * sa.local_offset;
		const Eigen::Vector3d lever_b = placement_b.rotation() * sb.local_offset;
		const Eigen::Vector3d center_a = placement_a.translation() + lever_a;
		const Eigen::Vector3d center_b = placement_b.translation() + lever_b;

		const Eigen::Vector3d delta = center_a - center_b;
		const double center_dist = delta.norm();
		const double signed_dist = center_dist - (sa.radius_m + sb.radius_m);
		eval.min_distance_m = std::min(eval.min_distance_m, signed_dist);
		if (signed_dist < config_.hard_stop_distance_m)
		{
			eval.hard_violation = true;
		}
		if (signed_dist >= config_.influence_distance_m || center_dist < kMinDirectionNorm)
		{
			continue;
		}
		const Eigen::Vector3d normal = delta / center_dist;
		fillPointJacobian(model, data, sa.frame_id, lever_a, point_jac_a_);
		fillPointJacobian(model, data, sb.frame_id, lever_b, point_jac_b_);
		dist_jac_.noalias() = normal.transpose() * (point_jac_a_ - point_jac_b_);
		addConstraintRow(signed_dist, dist_jac_);
	}

	for (const auto & pair : plane_pairs_)
	{
		const auto & sa = spheres_[pair.sphere_index];
		const auto & plane = planes_[pair.plane_index];
		const auto & placement_a = data.oMf[sa.frame_id];
		const auto & placement_p = data.oMf[plane.frame_id];

		const Eigen::Vector3d lever_a = placement_a.rotation() * sa.local_offset;
		const Eigen::Vector3d center_a = placement_a.translation() + lever_a;
		const Eigen::Vector3d world_normal = placement_p.rotation() * plane.local_normal;
		const Eigen::Vector3d rel = center_a - placement_p.translation();
		const double signed_dist = world_normal.dot(rel) - plane.offset_m - sa.radius_m;

		eval.min_distance_m = std::min(eval.min_distance_m, signed_dist);
		if (signed_dist < config_.hard_stop_distance_m)
		{
			eval.hard_violation = true;
		}
		if (signed_dist >= config_.influence_distance_m)
		{
			continue;
		}
		fillPointJacobian(model, data, sa.frame_id, lever_a, point_jac_a_);
		fillPointJacobian(model, data, plane.frame_id, rel, point_jac_b_);
		dist_jac_.noalias() = world_normal.transpose() * (point_jac_a_ - point_jac_b_);
		addConstraintRow(signed_dist, dist_jac_);
	}

	eval.active_inequalities = static_cast<std::size_t>(row);
	return eval;
}

} // namespace unistackbot_wbc_plugins
