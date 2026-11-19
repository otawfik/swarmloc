#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "swarmloc/chi2.hpp"
#include "swarmloc/experiment.hpp"

using namespace swarmloc;
using Catch::Approx;

TEST_CASE("chi-square quantiles match tables") {
  CHECK(chi2_quantile(0.95, 1) == Approx(3.841459).epsilon(1e-6));
  CHECK(chi2_quantile(0.95, 3) == Approx(7.814728).epsilon(1e-6));
  CHECK(chi2_quantile(0.999, 3) == Approx(16.266236).epsilon(1e-6));
  CHECK(chi2_quantile(0.025, 9) == Approx(2.700389).epsilon(1e-6));
  CHECK(chi2_quantile(0.975, 9) == Approx(19.022768).epsilon(1e-6));
}

TEST_CASE("chi-square CDF inverts the quantile, including large dof") {
  for (double dof : {1.0, 3.0, 9.0, 500.0, 4500.0}) {
    for (double p : {0.025, 0.5, 0.975}) {
      CHECK(chi2_cdf(chi2_quantile(p, dof), dof) == Approx(p).margin(1e-9));
    }
  }
}

TEST_CASE("Monte Carlo NEES bounds shrink toward the dof") {
  const Interval few = chi2_mean_bounds(10, 9);
  const Interval many = chi2_mean_bounds(1000, 9);
  CHECK(few.lo < many.lo);
  CHECK(few.hi > many.hi);
  // 1000 runs x dof 9: 9 +/- 1.96 * sqrt(2 * 9 / 1000) ~ [8.74, 9.27]
  CHECK(many.lo == Approx(8.74).margin(0.02));
  CHECK(many.hi == Approx(9.27).margin(0.02));
}

TEST_CASE("Wilson interval behaves at the edges") {
  const Interval zero = wilson(0, 1000);
  CHECK(zero.lo == Approx(0.0).margin(1e-12));
  CHECK(zero.hi == Approx(0.00383).margin(1e-4));
  const Interval all = wilson(1000, 1000);
  CHECK(all.hi == 1.0);
  CHECK(all.lo == Approx(0.99617).margin(1e-4));
}
