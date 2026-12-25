#include "unistackbot_wbc_plugins/qp_solver.hpp"

#include <algorithm>
#include <cmath>

namespace unistackbot_wbc_plugins
{
namespace
{

constexpr double kMinRowNorm = 1.0e-12;
constexpr double kActiveDualEps = 1.0e-6;
constexpr double kActivePrimalEps = 1.0e-4;
constexpr double kPolishDualTol = 1.0e-6;

bool isFiniteMatrix(const Eigen::MatrixXd & mat) noexcept
{
	return mat.allFinite();
}

bool isFiniteVector(const Eigen::VectorXd & vec) noexcept
{
	return vec.allFinite();
}

} // namespace

bool EigenAdmmQpSolver::configure(std::size_t max_variables, std::size_t max_linear_constraints, const QpSettings & settings)
{
	if (max_variables == 0 || settings.max_iterations <= 0 || !std::isfinite(settings.absolute_tolerance) || settings.absolute_tolerance <= 0.0 ||
		!std::isfinite(settings.relative_tolerance) || settings.relative_tolerance < 0.0 || !std::isfinite(settings.rho_initial) || settings.rho_initial <= 0.0 ||
		!std::isfinite(settings.rho_min) || settings.rho_min <= 0.0 || !std::isfinite(settings.rho_max) || settings.rho_max < settings.rho_min ||
		!std::isfinite(settings.sigma) || settings.sigma <= 0.0 || !std::isfinite(settings.alpha) || settings.alpha <= 0.0 || settings.alpha >= 2.0 ||
		!std::isfinite(settings.equality_rho_scale) || settings.equality_rho_scale < 1.0 || settings.rho_update_interval <= 0)
	{
		configured_ = false;
		return false;
	}

	settings_ = settings;
	max_variables_ = max_variables;
	max_linear_constraints_ = max_linear_constraints;

	const Eigen::Index n = static_cast<Eigen::Index>(max_variables_);
	const Eigen::Index m = static_cast<Eigen::Index>(max_linear_constraints_);
	const Eigen::Index total = n + m;

	sym_hessian_.resize(n, n);
	kkt_matrix_.resize(n, n);
	scaled_a_.resize(m, n);
	row_scale_.resize(m);
	lower_all_.resize(total);
	upper_all_.resize(total);
	rho_vec_.resize(total);
	inv_rho_vec_.resize(total);
	x_curr_.resize(n);
	x_tilde_.resize(n);
	x_hat_.resize(n);
	z_curr_.resize(total);
	z_prev_.resize(total);
	z_hat_.resize(total);
	y_dual_.resize(total);
	rhs_.resize(n);
	ax_curr_.resize(total);
	hx_curr_.resize(n);
	cty_curr_.resize(n);
	temp_vars_.resize(n);
	temp_cons_.resize(total);
	ldlt_.compute(Eigen::MatrixXd::Identity(n, n));

	polish_kkt_.resize(total, total);
	polish_rhs_.resize(total);
	polish_sol_.resize(total);
	polish_res_.resize(n);
	polish_ldlt_.compute(Eigen::MatrixXd::Identity(total, total));
	active_indices_.resize(total, 2);

	configured_ = true;
	return true;
}

bool EigenAdmmQpSolver::tryPolish(
	std::size_t num_vars, std::size_t total_constraints, const Eigen::MatrixXd & hessian, const Eigen::VectorXd & gradient, const Eigen::VectorXd & lower_bound,
	const Eigen::VectorXd & upper_bound, const Eigen::MatrixXd & constraint_matrix, const Eigen::VectorXd & constraint_lower, const Eigen::VectorXd & constraint_upper, Eigen::VectorXd & x_work)
{
	const Eigen::Index n = static_cast<Eigen::Index>(num_vars);
	const Eigen::Index m = static_cast<Eigen::Index>(total_constraints - num_vars);
	const Eigen::Index total = static_cast<Eigen::Index>(total_constraints);

	// Identify active constraints from the converged ADMM iterate.
	Eigen::Index active_count = 0;
	for (Eigen::Index i = 0; i < total; ++i)
	{
		const double lo = lower_all_(i);
		const double hi = upper_all_(i);
		const double zi = z_curr_(i);
		const double yi = y_dual_(i);
		if (hi - lo <= settings_.equality_tolerance)
		{
			active_indices_(active_count, 0) = static_cast<int>(i);
			active_indices_(active_count, 1) = 0;
			++active_count;
		}
		else if (lo > -0.5 * kQpInfinity && std::abs(zi - lo) <= kActivePrimalEps && yi < -kActiveDualEps)
		{
			active_indices_(active_count, 0) = static_cast<int>(i);
			active_indices_(active_count, 1) = -1;
			++active_count;
		}
		else if (hi < 0.5 * kQpInfinity && std::abs(zi - hi) <= kActivePrimalEps && yi > kActiveDualEps)
		{
			active_indices_(active_count, 0) = static_cast<int>(i);
			active_indices_(active_count, 1) = 1;
			++active_count;
		}
	}

	if (active_count == 0 || active_count > n)
	{
		return false;
	}

	// Factorize regularized Hessian H_reg = H + delta * I (strictly SPD).
	auto h_reg = kkt_matrix_.topLeftCorner(n, n);
	h_reg.noalias() = sym_hessian_.topLeftCorner(n, n);
	h_reg.diagonal().array() += settings_.polish_regularization;
	ldlt_.compute(h_reg);
	if (ldlt_.info() != Eigen::Success)
	{
		return false;
	}

	// x0 = -H_reg^{-1} g
	auto x0 = x_tilde_.head(n);
	x0.noalias() = -gradient;
	ldlt_.solveInPlace(x0);
	if (!x0.allFinite())
	{
		return false;
	}

	// Build active constraint rows C_a (active_count x n) in polish_kkt_ top-left (reused via Schur complement).
	// Store C_a^T in temp columns using polish_kkt_.block(0, 0, active_count, n) then compute M = H_reg^{-1} C_a^T.
	// Wait: active_count <= n <= total, so we can safely use polish_kkt_ blocks!
	// Specifically, let C_a be stored in scaled_a_? No, m could be smaller than active_count.
	// Let's use polish_kkt_.topLeftCorner(active_count, active_count) for Schur S, and solve column by column
	// using polish_res_ (size n) so zero extra memory is needed!
	auto schur = polish_kkt_.topLeftCorner(active_count, active_count);
	auto b_act = polish_rhs_.head(active_count);

	for (Eigen::Index k = 0; k < active_count; ++k)
	{
		const Eigen::Index row = active_indices_(k, 0);
		const int side = active_indices_(k, 1);
		if (row < n)
		{
			b_act(k) = (side < 0) ? lower_bound(row) : ((side > 0) ? upper_bound(row) : 0.5 * (lower_bound(row) + upper_bound(row)));
			polish_res_.head(n).setZero();
			polish_res_(row) = 1.0;
		}
		else
		{
			const Eigen::Index a_row = row - n;
			b_act(k) = (side < 0) ? constraint_lower(a_row) : ((side > 0) ? constraint_upper(a_row) : 0.5 * (constraint_lower(a_row) + constraint_upper(a_row)));
			polish_res_.head(n).noalias() = constraint_matrix.row(a_row).transpose();
		}
		// rhs_k = C_a[k] * x0 - b_act[k]
		const double ca_x0 = polish_res_.head(n).dot(x0);
		b_act(k) = ca_x0 - b_act(k);

		// m_k = H_reg^{-1} c_k^T
		auto col_vec = polish_res_.head(n);
		ldlt_.solveInPlace(col_vec);
		if (!col_vec.allFinite())
		{
			return false;
		}
		// Fill column k of Schur matrix S(j, k) = c_j * m_k.
		for (Eigen::Index j = 0; j < active_count; ++j)
		{
			const Eigen::Index rj = active_indices_(j, 0);
			if (rj < n)
			{
				schur(j, k) = polish_res_(rj);
			}
			else
			{
				schur(j, k) = constraint_matrix.row(rj - n).dot(polish_res_.head(n));
			}
		}
		schur(k, k) += settings_.polish_regularization;
	}

	schur = 0.5 * (schur + schur.transpose());
	polish_ldlt_.compute(schur);
	if (polish_ldlt_.info() != Eigen::Success)
	{
		return false;
	}

	auto lambda = polish_sol_.head(active_count);
	lambda.noalias() = b_act;
	polish_ldlt_.solveInPlace(lambda);
	if (!lambda.allFinite())
	{
		return false;
	}

	// Verify dual multiplier signs for inequality active constraints.
	for (Eigen::Index k = 0; k < active_count; ++k)
	{
		const int side = active_indices_(k, 1);
		if (side < 0 && lambda(k) > kPolishDualTol)
		{
			return false;
		}
		if (side > 0 && lambda(k) < -kPolishDualTol)
		{
			return false;
		}
	}

	// Recover x_polish = x0 - H_reg^{-1} (C_a^T lambda) = -H_reg^{-1} (g + C_a^T lambda).
	auto rhs_total = rhs_.head(n);
	rhs_total.noalias() = -gradient;
	for (Eigen::Index k = 0; k < active_count; ++k)
	{
		const Eigen::Index row = active_indices_(k, 0);
		if (row < n)
		{
			rhs_total(row) -= lambda(k);
		}
		else
		{
			rhs_total.noalias() -= lambda(k) * constraint_matrix.row(row - n).transpose();
		}
	}
	ldlt_.solveInPlace(rhs_total);
	if (!rhs_total.allFinite())
	{
		return false;
	}

	// Verify primal feasibility of polished candidate.
	const double feas_tol = 10.0 * settings_.absolute_tolerance;
	for (Eigen::Index i = 0; i < n; ++i)
	{
		if (rhs_total(i) < lower_bound(i) - feas_tol || rhs_total(i) > upper_bound(i) + feas_tol)
		{
			return false;
		}
	}
	for (Eigen::Index i = 0; i < m; ++i)
	{
		const double val = constraint_matrix.row(i).dot(rhs_total);
		if (val < constraint_lower(i) - feas_tol || val > constraint_upper(i) + feas_tol)
		{
			return false;
		}
	}

	// Verify stationary residual improvement.
	auto grad_check = temp_vars_.head(n);
	grad_check.noalias() = hessian * rhs_total + gradient;
	for (Eigen::Index k = 0; k < active_count; ++k)
	{
		const Eigen::Index row = active_indices_(k, 0);
		if (row < n)
		{
			grad_check(row) += lambda(k);
		}
		else
		{
			grad_check.noalias() += lambda(k) * constraint_matrix.row(row - n).transpose();
		}
	}
	const double dual_err = grad_check.lpNorm<Eigen::Infinity>();
	if (!std::isfinite(dual_err) || dual_err > 10.0 * settings_.absolute_tolerance)
	{
		return false;
	}

	x_work.head(n).noalias() = rhs_total;
	return true;
}

QpResult EigenAdmmQpSolver::solve(
	const Eigen::MatrixXd & hessian, const Eigen::VectorXd & gradient, const Eigen::VectorXd & lower_bound, const Eigen::VectorXd & upper_bound, const Eigen::MatrixXd & constraint_matrix,
	const Eigen::VectorXd & constraint_lower, const Eigen::VectorXd & constraint_upper, Eigen::VectorXd & solution)
{
	QpResult result{};
	result.status = QpStatus::kInvalidInput;
	if (!configured_)
	{
		return result;
	}

	const Eigen::Index n = hessian.rows();
	const Eigen::Index m = constraint_matrix.rows();
	if (n <= 0 || hessian.cols() != n || static_cast<std::size_t>(n) > max_variables_ || gradient.size() != n || lower_bound.size() != n || upper_bound.size() != n ||
		static_cast<std::size_t>(m) > max_linear_constraints_ || (m > 0 && constraint_matrix.cols() != n) || constraint_lower.size() != m || constraint_upper.size() != m)
	{
		return result;
	}

	if (!isFiniteMatrix(hessian) || !isFiniteVector(gradient) || !isFiniteVector(lower_bound) || !isFiniteVector(upper_bound) ||
		(m > 0 && (!isFiniteMatrix(constraint_matrix) || !isFiniteVector(constraint_lower) || !isFiniteVector(constraint_upper))))
	{
		return result;
	}

	for (Eigen::Index i = 0; i < n; ++i)
	{
		if (lower_bound(i) > upper_bound(i) + settings_.equality_tolerance)
		{
			result.status = QpStatus::kInfeasible;
			return result;
		}
	}
	for (Eigen::Index i = 0; i < m; ++i)
	{
		if (constraint_lower(i) > constraint_upper(i) + settings_.equality_tolerance)
		{
			result.status = QpStatus::kInfeasible;
			return result;
		}
	}

	if (solution.size() != n)
	{
		solution.resize(n);
	}

	// Symmetrize Hessian.
	auto h_sym = sym_hessian_.topLeftCorner(n, n);
	h_sym.noalias() = 0.5 * (hessian + hessian.transpose());

	// Fast path: unconstrained box-only problem whose unconstrained optimum is feasible.
	if (m == 0)
	{
		auto h_fast = kkt_matrix_.topLeftCorner(n, n);
		h_fast.noalias() = h_sym;
		ldlt_.compute(h_fast);
		if (ldlt_.info() == Eigen::Success && ldlt_.isPositive())
		{
			auto x_unc = x_curr_.head(n);
			x_unc.noalias() = -gradient;
			ldlt_.solveInPlace(x_unc);
			if (x_unc.allFinite())
			{
				bool feasible = true;
				for (Eigen::Index i = 0; i < n; ++i)
				{
					if (x_unc(i) < lower_bound(i) - settings_.absolute_tolerance || x_unc(i) > upper_bound(i) + settings_.absolute_tolerance)
					{
						feasible = false;
						break;
					}
				}
				if (feasible)
				{
					for (Eigen::Index i = 0; i < n; ++i)
					{
						solution(i) = std::clamp(x_unc(i), lower_bound(i), upper_bound(i));
					}
					result.status = QpStatus::kSolved;
					result.iterations = 1;
					result.primal_residual = 0.0;
					result.dual_residual = 0.0;
					result.polished = true;
					return result;
				}
			}
		}
	}

	const Eigen::Index total = n + m;
	auto a_scaled = scaled_a_.topLeftCorner(m, n);
	auto r_scale = row_scale_.head(m);
	auto lo_all = lower_all_.head(total);
	auto hi_all = upper_all_.head(total);

	for (Eigen::Index i = 0; i < n; ++i)
	{
		lo_all(i) = lower_bound(i);
		hi_all(i) = upper_bound(i);
	}
	for (Eigen::Index i = 0; i < m; ++i)
	{
		const double norm_inf = constraint_matrix.row(i).lpNorm<Eigen::Infinity>();
		if (norm_inf < kMinRowNorm)
		{
			if (constraint_lower(i) > settings_.absolute_tolerance || constraint_upper(i) < -settings_.absolute_tolerance)
			{
				result.status = QpStatus::kInfeasible;
				return result;
			}
			r_scale(i) = 1.0;
			a_scaled.row(i).setZero();
			lo_all(n + i) = -kQpInfinity;
			hi_all(n + i) = kQpInfinity;
		}
		else
		{
			r_scale(i) = norm_inf;
			const double inv_s = 1.0 / norm_inf;
			a_scaled.row(i).noalias() = constraint_matrix.row(i) * inv_s;
			lo_all(n + i) = (constraint_lower(i) <= -0.5 * kQpInfinity) ? -kQpInfinity : constraint_lower(i) * inv_s;
			hi_all(n + i) = (constraint_upper(i) >= 0.5 * kQpInfinity) ? kQpInfinity : constraint_upper(i) * inv_s;
		}
	}

	double rho = settings_.rho_initial;
	auto rho_v = rho_vec_.head(total);
	auto inv_rho_v = inv_rho_vec_.head(total);
	auto updateRhoAndFactorize = [&](double new_rho) -> bool
	{
		rho = std::clamp(new_rho, settings_.rho_min, settings_.rho_max);
		for (Eigen::Index i = 0; i < total; ++i)
		{
			const bool is_eq = (hi_all(i) - lo_all(i)) <= settings_.equality_tolerance;
			const double ri = is_eq ? std::min(settings_.rho_max, rho * settings_.equality_rho_scale) : rho;
			rho_v(i) = ri;
			inv_rho_v(i) = 1.0 / ri;
		}
		auto kkt = kkt_matrix_.topLeftCorner(n, n);
		kkt.noalias() = h_sym;
		for (Eigen::Index i = 0; i < n; ++i)
		{
			kkt(i, i) += settings_.sigma + rho_v(i);
		}
		if (m > 0)
		{
			for (Eigen::Index i = 0; i < m; ++i)
			{
				kkt.noalias() += rho_v(n + i) * (a_scaled.row(i).transpose() * a_scaled.row(i));
			}
		}
		ldlt_.compute(kkt);
		return ldlt_.info() == Eigen::Success;
	};

	if (!updateRhoAndFactorize(rho))
	{
		result.status = QpStatus::kInvalidInput;
		return result;
	}

	auto x = x_curr_.head(n);
	auto x_t = x_tilde_.head(n);
	auto x_h = x_hat_.head(n);
	auto z = z_curr_.head(total);
	auto z_p = z_prev_.head(total);
	auto z_h = z_hat_.head(total);
	auto y = y_dual_.head(total);
	auto rhs = rhs_.head(n);
	auto ax = ax_curr_.head(total);
	auto hx = hx_curr_.head(n);
	auto cty = cty_curr_.head(n);

	x.setZero();
	for (Eigen::Index i = 0; i < n; ++i)
	{
		if (lo_all(i) > 0.0)
		{
			x(i) = lo_all(i);
		}
		else if (hi_all(i) < 0.0)
		{
			x(i) = hi_all(i);
		}
	}
	z.head(n).noalias() = x;
	if (m > 0)
	{
		z.tail(m).noalias() = a_scaled * x;
		for (Eigen::Index i = 0; i < m; ++i)
		{
			z(n + i) = std::clamp(z(n + i), lo_all(n + i), hi_all(n + i));
		}
	}
	y.setZero();

	const double alpha = settings_.alpha;
	const double one_minus_alpha = 1.0 - alpha;
	const double g_norm = gradient.lpNorm<Eigen::Infinity>();

	bool converged = false;
	double last_primal_res = std::numeric_limits<double>::infinity();
	double last_dual_res = std::numeric_limits<double>::infinity();
	int iter = 0;

	for (iter = 1; iter <= settings_.max_iterations; ++iter)
	{
		z_p.noalias() = z;

		// Build RHS: sigma * x - g + C^T (R z - y)
		auto rz_minus_y = temp_cons_.head(total);
		rz_minus_y.array() = rho_v.array() * z.array() - y.array();

		rhs.noalias() = settings_.sigma * x - gradient + rz_minus_y.head(n);
		if (m > 0)
		{
			rhs.noalias() += a_scaled.transpose() * rz_minus_y.tail(m);
		}

		x_t.noalias() = rhs;
		ldlt_.solveInPlace(x_t);
		if (!x_t.allFinite())
		{
			result.status = QpStatus::kInvalidInput;
			return result;
		}

		// Over-relaxation.
		x_h.noalias() = alpha * x_t + one_minus_alpha * x;
		x.noalias() = x_h;

		ax.head(n).noalias() = x_t;
		if (m > 0)
		{
			ax.tail(m).noalias() = a_scaled * x_t;
		}
		z_h.noalias() = alpha * ax + one_minus_alpha * z_p;

		// Project z onto [lo_all, hi_all] and update dual y.
		for (Eigen::Index i = 0; i < total; ++i)
		{
			const double v = z_h(i) + inv_rho_v(i) * y(i);
			const double z_new = std::clamp(v, lo_all(i), hi_all(i));
			z(i) = z_new;
			y(i) += rho_v(i) * (z_h(i) - z_new);
		}

		// Check convergence periodically (and on final iteration).
		const bool check_now = (iter % 5 == 0) || (iter == settings_.max_iterations);
		if (!check_now)
		{
			continue;
		}

		// Evaluate unscaled residuals:
		// Primal residual: max(|x - z_box|, |A x - S * z_lin|)
		ax.head(n).noalias() = x;
		if (m > 0)
		{
			ax.tail(m).noalias() = a_scaled * x;
		}

		double r_prim = 0.0;
		double scale_prim = 0.0;
		for (Eigen::Index i = 0; i < n; ++i)
		{
			r_prim = std::max(r_prim, std::abs(ax(i) - z(i)));
			scale_prim = std::max(scale_prim, std::max(std::abs(ax(i)), std::abs(z(i))));
		}
		for (Eigen::Index i = 0; i < m; ++i)
		{
			const double s = r_scale(i);
			r_prim = std::max(r_prim, s * std::abs(ax(n + i) - z(n + i)));
			scale_prim = std::max(scale_prim, s * std::max(std::abs(ax(n + i)), std::abs(z(n + i))));
		}

		// Dual residual: ||H x + g + C^T y||_inf
		hx.noalias() = h_sym * x;
		cty.noalias() = y.head(n);
		if (m > 0)
		{
			cty.noalias() += a_scaled.transpose() * y.tail(m);
		}
		auto dual_vec = temp_vars_.head(n);
		dual_vec.noalias() = hx + gradient + cty;
		const double r_dual = dual_vec.lpNorm<Eigen::Infinity>();
		const double scale_dual = std::max({hx.lpNorm<Eigen::Infinity>(), g_norm, cty.lpNorm<Eigen::Infinity>()});

		last_primal_res = r_prim;
		last_dual_res = r_dual;

		const double eps_prim = settings_.absolute_tolerance + settings_.relative_tolerance * scale_prim;
		const double eps_dual = settings_.absolute_tolerance + settings_.relative_tolerance * scale_dual;

		if (r_prim <= eps_prim && r_dual <= eps_dual)
		{
			converged = true;
			break;
		}

		// Adaptive rho update.
		if (iter % settings_.rho_update_interval == 0 && iter < settings_.max_iterations)
		{
			const double prim_ratio = r_prim / std::max(scale_prim, 1.0e-8);
			const double dual_ratio = r_dual / std::max(scale_dual, 1.0e-8);
			if (prim_ratio > 1.0e-12 && dual_ratio > 1.0e-12)
			{
				const double factor = std::sqrt(prim_ratio / dual_ratio);
				if (factor > 3.0 || factor < (1.0 / 3.0))
				{
					const double next_rho = std::clamp(rho * factor, settings_.rho_min, settings_.rho_max);
					if (std::abs(next_rho - rho) / rho > 0.25)
					{
						if (!updateRhoAndFactorize(next_rho))
						{
							result.status = QpStatus::kInvalidInput;
							return result;
						}
					}
				}
			}
		}
	}

	// Optional active-set KKT polish for machine-precision active constraints.
	bool polished = false;
	if (settings_.enable_polish && converged)
	{
		polished = tryPolish(
			static_cast<std::size_t>(n), static_cast<std::size_t>(total), h_sym, gradient, lower_bound, upper_bound, constraint_matrix, constraint_lower, constraint_upper, x_curr_);
		if (polished)
		{
			last_primal_res = 0.0;
			last_dual_res = 0.0;
		}
	}

	// Final feasibility audit if not converged.
	if (!converged)
	{
		double max_violation = 0.0;
		for (Eigen::Index i = 0; i < n; ++i)
		{
			max_violation = std::max(max_violation, std::max(lower_bound(i) - x(i), x(i) - upper_bound(i)));
		}
		for (Eigen::Index i = 0; i < m; ++i)
		{
			const double val = constraint_matrix.row(i).dot(x);
			max_violation = std::max(max_violation, std::max(constraint_lower(i) - val, val - constraint_upper(i)));
		}
		if (max_violation > 1.0e-3)
		{
			result.status = QpStatus::kInfeasible;
			result.iterations = iter;
			result.primal_residual = last_primal_res;
			result.dual_residual = last_dual_res;
			solution.noalias() = x;
			return result;
		}
	}

	solution.noalias() = x;
	result.status = converged ? QpStatus::kSolved : QpStatus::kMaxIterations;
	result.iterations = iter;
	result.primal_residual = last_primal_res;
	result.dual_residual = last_dual_res;
	result.polished = polished;
	return result;
}

std::unique_ptr<QpSolver> createDefaultQpSolver()
{
	return std::make_unique<EigenAdmmQpSolver>();
}

} // namespace unistackbot_wbc_plugins
