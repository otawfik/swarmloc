#pragma once

namespace swarmloc {

// Regularised lower incomplete gamma function P(a, x).
double gamma_p(double a, double x);

// Chi-square CDF and quantile for `dof` degrees of freedom (dof may be large:
// Monte Carlo NEES bounds use dof = runs * state dimension).
double chi2_cdf(double x, double dof);
double chi2_quantile(double p, double dof);

}  // namespace swarmloc
