#ifndef UNISTACKBOT_WBC_PLUGINS__QP_SOLVER_HPP_
#define UNISTACKBOT_WBC_PLUGINS__QP_SOLVER_HPP_

#include <cstddef>
#include <limits>
#include <memory>

#include <Eigen/Cholesky>
#include <Eigen/Core>

namespace unistackbot_wbc_plugins
{

inline constexpr double kQpInfinity = 1.0e20;

enum class QpStatus
{
	kSolved = 0,
	kMaxIterations,
	kInfeasible,
	kInvalidInput
};

struct QpSettings
{
	int max_iterations = 400;
	double absolute_tolerance = 1.0e-6;
	double relative_tolerance = 1.0e-6;
	double rho_initial = 0.5;
	double rho_min = 1.0e-6;
	double rho_max = 1.0e6;
	double sigma = 1.0e-6;
	double alpha = 1.6;
	double equality_rho_scale = 1.0e3;
	double equality_tolerance = 1.0e-9;
	double polish_regularization = 1.0e-9;
	int rho_update_interval = 25;
	bool enable_polish = true;
};

struct QpResult
{
	QpStatus status = QpStatus::kInvalidInput;
	int iterations = 0;
	double primal_residual = std::numeric_limits<double>::infinity();
	double dual_residual = std::numeric_limits<double>::infinity();
	bool polished = false;
};

// Abstract dense convex QP interface:
//   minimize   0.5 * x^T H x + g^T x
//   subject to lower_bound <= x <= upper_bound
//              lower_a <= A x <= upper_a
// Equality constraints are represented by lower_a(i) == upper_a(i).
class QpSolver
{
public:
	virtual ~QpSolver() = default;

	virtual bool configure(std::size_t max_variables, std::size_t max_linear_constraints, const QpSettings & settings) = 0;

	virtual QpResult solve(const Eigen::MatrixXd & hessian, const Eigen::VectorXd & gradient, const Eigen::VectorXd & lower_bound, const Eigen::VectorXd & upper_bound, const Eigen::MatrixXd & constraint_matrix, const Eigen::VectorXd & constraint_lower, const Eigen::VectorXd & constraint_upper, Eigen::VectorXd & solution) = 0;
};

// Preallocated pure-Eigen OSQP-style scaled ADMM solver with optional active-set KKT polish.
// Performs zero heap allocations inside solve() once configure() succeeds.
class EigenAdmmQpSolver final : public QpSolver
{
public:
	bool configure(std::size_t max_variables, std::size_t max_linear_constraints, const QpSettings & settings) override;

	QpResult solve(const Eigen::MatrixXd & hessian, const Eigen::VectorXd & gradient, const Eigen::VectorXd & lower_bound, const Eigen::VectorXd & upper_bound, const Eigen::MatrixXd & constraint_matrix, const Eigen::VectorXd & constraint_lower, const Eigen::VectorXd & constraint_upper, Eigen::VectorXd & solution) override;

private:
	bool tryPolish(std::size_t num_vars, std::size_t total_constraints, const Eigen::MatrixXd & hessian, const Eigen::VectorXd & gradient, const Eigen::VectorXd & lower_bound, const Eigen::VectorXd & upper_bound, const Eigen::MatrixXd & constraint_matrix, const Eigen::VectorXd & constraint_lower, const Eigen::VectorXd & constraint_upper, Eigen::VectorXd & x_work);

	QpSettings settings_{};
	std::size_t max_variables_ = 0;
	std::size_t max_linear_constraints_ = 0;
	bool configured_ = false;

	// Preallocated workspaces (sized in configure()).
	Eigen::MatrixXd sym_hessian_;
	Eigen::MatrixXd kkt_matrix_;
	Eigen::MatrixXd scaled_a_;
	Eigen::VectorXd row_scale_;
	Eigen::VectorXd lower_all_;
	Eigen::VectorXd upper_all_;
	Eigen::VectorXd rho_vec_;
	Eigen::VectorXd inv_rho_vec_;
	Eigen::VectorXd x_curr_;
	Eigen::VectorXd x_tilde_;
	Eigen::VectorXd x_hat_;
	Eigen::VectorXd z_curr_;
	Eigen::VectorXd z_prev_;
	Eigen::VectorXd z_hat_;
	Eigen::VectorXd y_dual_;
	Eigen::VectorXd rhs_;
	Eigen::VectorXd ax_curr_;
	Eigen::VectorXd hx_curr_;
	Eigen::VectorXd cty_curr_;
	Eigen::VectorXd temp_vars_;
	Eigen::VectorXd temp_cons_;
	Eigen::LDLT<Eigen::MatrixXd> ldlt_;

	// Polish workspaces.
	Eigen::MatrixXd polish_kkt_;
	Eigen::VectorXd polish_rhs_;
	Eigen::VectorXd polish_sol_;
	Eigen::VectorXd polish_res_;
	Eigen::LDLT<Eigen::MatrixXd> polish_ldlt_;
	Eigen::MatrixXi active_indices_;
};

std::unique_ptr<QpSolver> createDefaultQpSolver();

} // namespace unistackbot_wbc_plugins

#endif // UNISTACKBOT_WBC_PLUGINS__QP_SOLVER_HPP_
