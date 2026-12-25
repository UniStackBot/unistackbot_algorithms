#include "unistackbot_wbc_plugins/qp_solver.hpp"

#include <atomic>
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <new>

namespace
{

std::atomic<bool> g_count_allocs{false};
std::atomic<std::size_t> g_alloc_count{0};

} // namespace

#if !defined(__SANITIZE_ADDRESS__) && !defined(__SANITIZE_THREAD__)
void * operator new(std::size_t size)
{
	if (g_count_allocs.load(std::memory_order_relaxed))
	{
		g_alloc_count.fetch_add(1, std::memory_order_relaxed);
	}
	void * ptr = std::malloc(size ? size : 1);
	if (!ptr)
	{
		throw std::bad_alloc();
	}
	return ptr;
}

void operator delete(void * ptr) noexcept
{
	std::free(ptr);
}

void operator delete(void * ptr, std::size_t) noexcept
{
	std::free(ptr);
}
#endif

namespace
{

using namespace unistackbot_wbc_plugins;

void testUnconstrainedFastPath()
{
	EigenAdmmQpSolver solver;
	QpSettings settings{};
	assert(solver.configure(4, 0, settings));

	Eigen::MatrixXd hessian = Eigen::MatrixXd::Identity(4, 4) * 2.0;
	hessian(0, 1) = 0.3;
	hessian(1, 0) = 0.3;
	Eigen::VectorXd grad(4);
	grad << -1.0, 0.5, -0.8, 0.2;
	Eigen::VectorXd lb = Eigen::VectorXd::Constant(4, -5.0);
	Eigen::VectorXd ub = Eigen::VectorXd::Constant(4, 5.0);
	Eigen::MatrixXd empty_a(0, 4);
	Eigen::VectorXd empty_v(0);
	Eigen::VectorXd sol(4);

	const QpResult res = solver.solve(hessian, grad, lb, ub, empty_a, empty_v, empty_v, sol);
	assert(res.status == QpStatus::kSolved);
	const Eigen::VectorXd expected = -hessian.ldlt().solve(grad);
	assert((sol - expected).lpNorm<Eigen::Infinity>() < 1.0e-10);
}

void testBoxConstrainedKkt()
{
	EigenAdmmQpSolver solver;
	QpSettings settings{};
	assert(solver.configure(5, 0, settings));

	Eigen::MatrixXd m(5, 5);
	m << 2.0, 0.5, 0.1, 0.0, -0.2,
		0.5, 3.0, -0.3, 0.2, 0.1,
		0.1, -0.3, 1.5, 0.4, 0.0,
		0.0, 0.2, 0.4, 2.5, -0.1,
		-0.2, 0.1, 0.0, -0.1, 1.8;
	const Eigen::MatrixXd hessian = m.transpose() * m + Eigen::MatrixXd::Identity(5, 5);
	Eigen::VectorXd grad(5);
	grad << -4.0, 3.0, -5.0, 2.0, -3.5;
	Eigen::VectorXd lb(5);
	lb << -0.5, -0.4, -0.5, -0.3, -0.5;
	Eigen::VectorXd ub(5);
	ub << 0.4, 0.5, 0.3, 0.5, 0.25;
	Eigen::MatrixXd empty_a(0, 5);
	Eigen::VectorXd empty_v(0);
	Eigen::VectorXd sol(5);

	const QpResult res = solver.solve(hessian, grad, lb, ub, empty_a, empty_v, empty_v, sol);
	assert(res.status == QpStatus::kSolved);

	// Verify KKT optimality conditions for box-constrained strictly convex QP.
	const Eigen::VectorXd grad_opt = hessian * sol + grad;
	for (Eigen::Index i = 0; i < 5; ++i)
	{
		assert(sol(i) >= lb(i) - 1.0e-6);
		assert(sol(i) <= ub(i) + 1.0e-6);
		if (sol(i) > lb(i) + 1.0e-4 && sol(i) < ub(i) - 1.0e-4)
		{
			assert(std::abs(grad_opt(i)) < 1.0e-5);
		}
		else if (sol(i) <= lb(i) + 1.0e-4)
		{
			assert(grad_opt(i) >= -1.0e-4);
		}
		else
		{
			assert(grad_opt(i) <= 1.0e-4);
		}
	}
}

void testLinearEqualityAndInequality()
{
	// Minimize 0.5 * (x0^2 + x1^2 + x2^2) - 2*x0 - x1 - 3*x2
	// subject to x0 + x1 + x2 = 1.0,  x0 - x2 >= -0.2,  -1 <= x <= 1
	EigenAdmmQpSolver solver;
	QpSettings settings{};
	assert(solver.configure(3, 2, settings));

	Eigen::MatrixXd hessian = Eigen::MatrixXd::Identity(3, 3);
	Eigen::VectorXd grad(3);
	grad << -2.0, -1.0, -3.0;
	Eigen::VectorXd lb = Eigen::VectorXd::Constant(3, -1.0);
	Eigen::VectorXd ub = Eigen::VectorXd::Constant(3, 1.0);

	Eigen::MatrixXd mat_a(2, 3);
	mat_a << 1.0, 1.0, 1.0,
		1.0, 0.0, -1.0;
	Eigen::VectorXd la(2);
	la << 1.0, -0.2;
	Eigen::VectorXd ua(2);
	ua << 1.0, kQpInfinity;

	Eigen::VectorXd sol(3);
	const QpResult res = solver.solve(hessian, grad, lb, ub, mat_a, la, ua, sol);
	assert(res.status == QpStatus::kSolved);
	assert(std::abs(sol.sum() - 1.0) < 1.0e-6);
	assert((sol(0) - sol(2)) >= -0.2 - 1.0e-6);

	// Analytical optimum:
	// Without inequality: x = [1/3, -2/3, 4/3] -> violates x2 <= 1 and x0 - x2 = -1 < -0.2.
	// With x0 - x2 = -0.2 active and x0 + x1 + x2 = 1:
	// x0 = x2 - 0.2, x1 = 1.2 - 2*x2
	// obj(x2) = 0.5*((x2-0.2)^2 + (1.2-2*x2)^2 + x2^2) - 2*(x2-0.2) - (1.2-2*x2) - 3*x2
	// d/dx2 = (x2 - 0.2) - 2*(1.2 - 2*x2) + x2 - 2 + 2 - 3 = 6*x2 - 5.6 = 0 -> x2 = 5.6/6 = 14/15 = 0.933333...
	// x0 = 11/15 = 0.733333..., x1 = -10/15 = -0.666667... (all strictly inside [-1, 1]!)
	const Eigen::Vector3d expected(11.0 / 15.0, -10.0 / 15.0, 14.0 / 15.0);
	assert((sol - expected).lpNorm<Eigen::Infinity>() < 1.0e-6);
}

void testInfeasibleDetection()
{
	EigenAdmmQpSolver solver;
	QpSettings settings{};
	assert(solver.configure(2, 1, settings));

	Eigen::MatrixXd hessian = Eigen::MatrixXd::Identity(2, 2);
	Eigen::VectorXd grad = Eigen::VectorXd::Zero(2);
	Eigen::VectorXd lb = Eigen::VectorXd::Constant(2, 0.0);
	Eigen::VectorXd ub = Eigen::VectorXd::Constant(2, 1.0);
	Eigen::MatrixXd mat_a(1, 2);
	mat_a << 1.0, 1.0;
	Eigen::VectorXd la(1);
	la << 5.0;
	Eigen::VectorXd ua(1);
	ua << 5.0;

	Eigen::VectorXd sol(2);
	const QpResult res = solver.solve(hessian, grad, lb, ub, mat_a, la, ua, sol);
	assert(res.status == QpStatus::kInfeasible);
}

void testZeroHeapAllocationOnSolve()
{
	EigenAdmmQpSolver solver;
	QpSettings settings{};
	assert(solver.configure(18, 20, settings));

	Eigen::MatrixXd hessian = Eigen::MatrixXd::Identity(18, 18) * 5.0;
	Eigen::VectorXd grad = Eigen::VectorXd::LinSpaced(18, -2.0, 2.0);
	Eigen::VectorXd lb = Eigen::VectorXd::Constant(18, -0.5);
	Eigen::VectorXd ub = Eigen::VectorXd::Constant(18, 0.5);
	Eigen::MatrixXd mat_a = Eigen::MatrixXd::Zero(6, 18);
	for (Eigen::Index r = 0; r < 6; ++r)
	{
		mat_a(r, r) = 1.0;
		mat_a(r, r + 6) = 0.5;
	}
	Eigen::VectorXd la = Eigen::VectorXd::Constant(6, -0.2);
	Eigen::VectorXd ua = Eigen::VectorXd::Constant(6, 0.2);
	Eigen::VectorXd sol = Eigen::VectorXd::Zero(18);

	// Warm-up once then verify zero allocations on subsequent solves.
	const QpResult warmup = solver.solve(hessian, grad, lb, ub, mat_a, la, ua, sol);
	assert(warmup.status == QpStatus::kSolved);

	g_alloc_count.store(0, std::memory_order_relaxed);
	g_count_allocs.store(true, std::memory_order_relaxed);
	for (int i = 0; i < 20; ++i)
	{
		const QpResult res = solver.solve(hessian, grad, lb, ub, mat_a, la, ua, sol);
		assert(res.status == QpStatus::kSolved);
	}
	g_count_allocs.store(false, std::memory_order_relaxed);
	assert(g_alloc_count.load(std::memory_order_relaxed) == 0);
}

} // namespace

int main()
{
	testUnconstrainedFastPath();
	testBoxConstrainedKkt();
	testLinearEqualityAndInequality();
	testInfeasibleDetection();
	testZeroHeapAllocationOnSolve();
	std::cout << "test_qp_solver: ALL PASSED\n";
	return 0;
}
