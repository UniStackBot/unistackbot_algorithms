#ifndef UNISTACKBOT_WBC_PLUGINS__WBC_SOLVER_HPP_
#define UNISTACKBOT_WBC_PLUGINS__WBC_SOLVER_HPP_

#include "unistackbot_wbc_plugins/collision_constraints.hpp"
#include "unistackbot_wbc_plugins/qp_solver.hpp"
#include "unistackbot_wbc_plugins/wbc_types.hpp"

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

namespace unistackbot_wbc_plugins
{

// Morphology-blind Pinocchio + Hierarchical QP Whole-Body Velocity Controller.
// Supports arbitrary single-arm, dual-arm, and torso+dual-arm chains loaded from URDF.
class WbcSolver
{
public:
	explicit WbcSolver(std::unique_ptr<QpSolver> qp_solver = nullptr);

	bool configure(const WbcConfig & config, std::string & error_message);

	void reset(const Eigen::VectorXd & q_initial, const Eigen::VectorXd & dq_initial);

	std::size_t dof() const noexcept
	{
		return dof_;
	}

	std::size_t endEffectorCount() const noexcept
	{
		return ee_frame_ids_.size();
	}

	const WbcConfig & config() const noexcept
	{
		return config_;
	}

	bool computeForwardKinematics(const Eigen::VectorXd & q_external, std::vector<Eigen::Isometry3d> & poses_out) const;

	bool computeGravityCompensation(const Eigen::VectorXd & q_external, Eigen::VectorXd & effort_out) const;

	bool solveStep(const Eigen::VectorXd & q_current, const Eigen::VectorXd & dq_previous, const std::vector<EndEffectorCommand> & ee_commands, double dt_s, WbcStepOutput & output);

	static double stoppingVelocityLimit(double distance, double max_vel, double max_acc, double max_jerk, double dt_s) noexcept;

	static double smoothstep(double edge0, double edge1, double x) noexcept;

private:
	void mapExternalToPinocchioQ(const Eigen::VectorXd & q_external, Eigen::VectorXd & q_pin) const;

	void computeVelocityBounds(const Eigen::VectorXd & q_current, const Eigen::VectorXd & dq_previous, double dt_s, Eigen::VectorXd & lower_out, Eigen::VectorXd & upper_out) const;

	void assembleFrameJacobian(pinocchio::FrameIndex frame_id, Eigen::MatrixXd & jac_ext_out) const;

	bool configured_ = false;
	std::size_t dof_ = 0;
	WbcConfig config_{};
	std::unique_ptr<QpSolver> qp_solver_;

	pinocchio::Model full_model_;
	pinocchio::Model model_;
	mutable std::unique_ptr<pinocchio::Data> data_;

	std::vector<int> ext_to_pin_q_;
	std::vector<int> ext_to_pin_v_;
	std::vector<pinocchio::FrameIndex> ee_frame_ids_;
	CollisionConstraints collision_;

	// Preallocated solver workspaces.
	mutable Eigen::VectorXd q_pin_buf_;
	mutable Eigen::MatrixXd pin_jac_buf_;
	Eigen::MatrixXd ee_jac_buf_;
	Eigen::MatrixXd j_pos_all_;
	Eigen::MatrixXd j_rot_all_;
	Eigen::VectorXd v_pos_des_all_;
	Eigen::VectorXd v_rot_des_all_;
	Eigen::VectorXd w_pos_all_;
	Eigen::VectorXd w_rot_all_;

	Eigen::VectorXd v_lower_;
	Eigen::VectorXd v_upper_;
	Eigen::MatrixXd col_a_;
	Eigen::VectorXd col_lower_;
	Eigen::VectorXd col_upper_;
	Eigen::MatrixXd col_hessian_;
	Eigen::VectorXd col_gradient_;

	Eigen::MatrixXd qp_hessian_;
	Eigen::VectorXd qp_gradient_;
	Eigen::MatrixXd qp_a_;
	Eigen::VectorXd qp_lower_;
	Eigen::VectorXd qp_upper_;
	Eigen::VectorXd dq_level1_;
	Eigen::VectorXd dq_level2_;
	Eigen::VectorXd dq_level3_;
	Eigen::VectorXd eq_rhs_pos_;
	Eigen::VectorXd eq_rhs_rot_;
	Eigen::VectorXd posture_target_vel_;
	Eigen::VectorXd posture_weights_;
};

} // namespace unistackbot_wbc_plugins

#endif // UNISTACKBOT_WBC_PLUGINS__WBC_SOLVER_HPP_
