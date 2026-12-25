#ifndef UNISTACKBOT_WBC_PLUGINS__COLLISION_CONSTRAINTS_HPP_
#define UNISTACKBOT_WBC_PLUGINS__COLLISION_CONSTRAINTS_HPP_

#include "unistackbot_wbc_plugins/wbc_types.hpp"

#include <cstddef>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

namespace unistackbot_wbc_plugins
{

struct CollisionEvaluation
{
	std::size_t active_inequalities = 0;
	double min_distance_m = 1.0e6;
	bool hard_violation = false;
};

// Generalized sphere-sphere and sphere-plane collision constraints built over any Pinocchio model.
class CollisionConstraints
{
public:
	bool configure(const pinocchio::Model & model, const std::vector<int> & external_to_pinocchio_v, const CollisionConfig & config, std::string & error_message);

	void reset();

	std::size_t maxConstraints() const noexcept
	{
		return sphere_pairs_.size() + plane_pairs_.size();
	}

	bool enabled() const noexcept
	{
		return enabled_;
	}

	// Evaluates active collision barrier inequalities (A_out * dq >= lower_out)
	// and smoothstep quadratic repulsion terms accumulated into (hessian_out, gradient_out).
	// Assumes pinocchio::computeJointJacobians + updateFramePlacements were already called on (model, data).
	CollisionEvaluation evaluate(
		const pinocchio::Model & model, pinocchio::Data & data, Eigen::MatrixXd & constraint_a, Eigen::VectorXd & constraint_lower, Eigen::VectorXd & constraint_upper, Eigen::MatrixXd & hessian_accum,
		Eigen::VectorXd & gradient_accum) const;

private:
	struct ResolvedSphere
	{
		std::string name;
		std::string group;
		pinocchio::FrameIndex frame_id = 0;
		Eigen::Vector3d local_offset = Eigen::Vector3d::Zero();
		double radius_m = 0.0;
	};

	struct ResolvedPlane
	{
		std::string name;
		std::string group;
		pinocchio::FrameIndex frame_id = 0;
		Eigen::Vector3d local_normal = Eigen::Vector3d::UnitZ();
		double offset_m = 0.0;
	};

	struct SpherePair
	{
		std::size_t first = 0;
		std::size_t second = 0;
	};

	struct SpherePlanePair
	{
		std::size_t sphere_index = 0;
		std::size_t plane_index = 0;
	};

	void fillPointJacobian(const pinocchio::Model & model, pinocchio::Data & data, pinocchio::FrameIndex frame_id, const Eigen::Vector3d & world_lever_arm, Eigen::MatrixXd & jacobian_out) const;

	bool enabled_ = false;
	std::size_t dof_ = 0;
	CollisionConfig config_{};
	std::vector<int> external_to_pin_v_;
	std::vector<ResolvedSphere> spheres_;
	std::vector<ResolvedPlane> planes_;
	std::vector<SpherePair> sphere_pairs_;
	std::vector<SpherePlanePair> plane_pairs_;

	mutable Eigen::MatrixXd frame_jac_a_;
	mutable Eigen::MatrixXd frame_jac_b_;
	mutable Eigen::MatrixXd point_jac_a_;
	mutable Eigen::MatrixXd point_jac_b_;
	mutable Eigen::RowVectorXd dist_jac_;
};

} // namespace unistackbot_wbc_plugins

#endif // UNISTACKBOT_WBC_PLUGINS__COLLISION_CONSTRAINTS_HPP_
