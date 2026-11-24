package org.team217.chickenlib.mpc;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Random;
import org.junit.jupiter.api.Test;

/** Checks the QP solver against exact solutions and the optimality (KKT) conditions. */
class QPSolverTest {

  /**
   * Solver settings with very tight tolerances, for accuracy checks.
   *
   * @return tight settings
   */
  private static QPSolver.Settings tight() {
    QPSolver.Settings s = new QPSolver.Settings();
    s.epsAbs = 1e-7;
    s.epsRel = 1e-7;
    s.maxIterations = 50000;
    return s;
  }

  /** With no constraints, the answer matches solving P x = -q directly. */
  @Test
  void unconstrainedMatchesDirectSolve() {
    Random rnd = new Random(1);
    int n = 6;
    double[][] m = new double[n][n];
    for (double[] row : m) {
      for (int j = 0; j < n; j++) {
        row[j] = rnd.nextGaussian();
      }
    }
    double[][] p = DenseMath.add(DenseMath.mul(DenseMath.transpose(m), m), DenseMath.identity(n));
    double[] q = new double[n];
    for (int i = 0; i < n; i++) {
      q[i] = rnd.nextGaussian();
    }
    QPSolver.Result r = new QPSolver(p, new double[0][n], tight()).solve(q, new double[0], new double[0]);

    double[] exact = new double[n];
    for (int i = 0; i < n; i++) {
      exact[i] = -q[i];
    }
    DenseMath.choleskySolveInPlace(DenseMath.cholesky(p), exact);
    for (int i = 0; i < n; i++) {
      assertEquals(exact[i], r.x[i], 1e-6);
    }
  }

  /** 200 random constrained problems all converge and satisfy the KKT optimality conditions. */
  @Test
  void randomConstrainedProblemsSatisfyKkt() {
    Random rnd = new Random(7);
    for (int t = 0; t < 200; t++) {
      int n = 3 + rnd.nextInt(8);
      int rows = 2 + rnd.nextInt(12);
      double[][] m = new double[n][n];
      for (double[] row : m) {
        for (int j = 0; j < n; j++) {
          row[j] = rnd.nextGaussian();
        }
      }
      double[][] p =
          DenseMath.add(DenseMath.mul(DenseMath.transpose(m), m), DenseMath.scale(DenseMath.identity(n), 0.1));
      double[][] a = new double[rows][n];
      for (double[] row : a) {
        for (int j = 0; j < n; j++) {
          row[j] = rnd.nextGaussian();
        }
      }
      double[] xf = new double[n];
      for (int i = 0; i < n; i++) {
        xf[i] = rnd.nextGaussian();
      }
      double[] ax = DenseMath.mul(a, xf);
      double[] l = new double[rows];
      double[] u = new double[rows];
      for (int i = 0; i < rows; i++) {
        l[i] = rnd.nextDouble() < 0.2 ? Double.NEGATIVE_INFINITY : ax[i] - rnd.nextDouble();
        u[i] = rnd.nextDouble() < 0.2 ? Double.POSITIVE_INFINITY : ax[i] + rnd.nextDouble();
      }
      double[] q = new double[n];
      for (int i = 0; i < n; i++) {
        q[i] = 5 * rnd.nextGaussian();
      }

      QPSolver.Result r = new QPSolver(p, a, tight()).solve(q, l, u);
      assertEquals(QPSolver.Status.SOLVED, r.status, "problem " + t + " did not converge");

      double[] grad = DenseMath.mul(p, r.x);
      double[] aty = new double[n];
      DenseMath.mulTransposeInto(a, r.y, aty);
      double[] axs = DenseMath.mul(a, r.x);
      double worst = 0;
      for (int i = 0; i < n; i++) {
        worst = Math.max(worst, Math.abs(grad[i] + q[i] + aty[i])); // stationarity
      }
      for (int i = 0; i < rows; i++) {
        worst = Math.max(worst, Math.max(l[i] - axs[i], axs[i] - u[i])); // feasibility
        if (r.y[i] > 1e-6) {
          worst = Math.max(worst, Math.abs(u[i] - axs[i])); // complementarity
        } else if (r.y[i] < -1e-6) {
          worst = Math.max(worst, Math.abs(axs[i] - l[i]));
        }
      }
      assertTrue(worst < 1e-4, "problem " + t + " KKT violation " + worst);
    }
  }
}
