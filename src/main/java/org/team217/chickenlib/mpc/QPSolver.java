package org.team217.chickenlib.mpc;

import java.util.Arrays;

/**
 * Dense convex quadratic-program solver for small problems:
 *
 * <pre>
 *   minimize    1/2 x^T P x + q^T x
 *   subject to  l &lt;= A x &lt;= u
 * </pre>
 *
 * <p>The algorithm is ADMM in the style of OSQP (Stellato et al., 2020): Ruiz equilibration,
 * over-relaxation, and adaptive step size (rho). It is a good fit for MPC because:
 *
 * <ul>
 *   <li>P and A are fixed when the solver is built; only q, l and u change each control loop, so
 *       the expensive matrix factorization is done once (and only redone if rho adapts).
 *   <li>It warm-starts naturally from the previous solution, so a typical control loop needs only
 *       tens of cheap iterations.
 *   <li>Each iteration is just matrix-vector products, so solve time is predictable, and an
 *       iteration cap gives a hard upper bound on time.
 *   <li>It degrades gracefully: if it runs out of iterations it still returns a usable, nearly
 *       optimal answer instead of failing.
 * </ul>
 *
 * <p>Use {@code Double.POSITIVE_INFINITY} / {@code NEGATIVE_INFINITY} for unbounded sides.
 *
 * <p>Not thread-safe: use one instance per thread.
 */
public final class QPSolver {

  /** Solver settings. Defaults are tuned for FRC-sized MPC problems. */
  public static final class Settings {
    /** Initial ADMM step size. */
    public double rho = 0.1;
    /** Regularization added to P (keeps the linear system positive definite). */
    public double sigma = 1e-6;
    /** Over-relaxation parameter, in (0, 2). */
    public double alpha = 1.6;
    /** Hard iteration cap. Bounds the worst-case solve time. */
    public int maxIterations = 1000;
    /** Absolute convergence tolerance. */
    public double epsAbs = 1e-4;
    /** Relative convergence tolerance. */
    public double epsRel = 1e-4;
    /** How often (in iterations) to check convergence. */
    public int checkInterval = 5;
    /** Whether to adapt rho during the solve (recommended). */
    public boolean adaptiveRho = true;
    /** How often (in iterations) to consider adapting rho. */
    public int adaptiveRhoInterval = 25;
    /** Only refactor when the suggested rho differs by more than this factor. */
    public double adaptiveRhoTolerance = 5.0;
    /** Number of Ruiz equilibration passes (0 disables scaling). */
    public int scalingIterations = 10;

    /** Creates settings with the default values. */
    public Settings() {}

    /**
     * Makes an independent copy, so later changes to this object don't affect a solver.
     *
     * @return a copy of these settings
     */
    public Settings copy() {
      Settings s = new Settings();
      s.rho = rho;
      s.sigma = sigma;
      s.alpha = alpha;
      s.maxIterations = maxIterations;
      s.epsAbs = epsAbs;
      s.epsRel = epsRel;
      s.checkInterval = checkInterval;
      s.adaptiveRho = adaptiveRho;
      s.adaptiveRhoInterval = adaptiveRhoInterval;
      s.adaptiveRhoTolerance = adaptiveRhoTolerance;
      s.scalingIterations = scalingIterations;
      return s;
    }
  }

  /** Solver outcome. */
  public enum Status {
    /** Converged to the requested tolerance. */
    SOLVED,
    /** Hit the iteration cap. The returned solution is the best available and usually still good. */
    MAX_ITERATIONS
  }

  /** Result of one solve. Arrays are owned by the caller (copies). */
  public static final class Result {
    /** The solution (primal variables). */
    public final double[] x;
    /** Constraint multipliers (dual variables): positive = pushing against the upper bound. */
    public final double[] y;
    /** Whether the solver converged or hit the iteration cap. */
    public final Status status;
    /** ADMM iterations used. */
    public final int iterations;
    /** Largest constraint violation of the solution (unscaled). */
    public final double primalResidual;
    /** Largest optimality error of the solution (unscaled). */
    public final double dualResidual;

    /**
     * Creates a result.
     *
     * @param x solution
     * @param y constraint multipliers
     * @param status solver outcome
     * @param iterations iterations used
     * @param prim primal residual
     * @param dual dual residual
     */
    Result(double[] x, double[] y, Status status, int iterations, double prim, double dual) {
      this.x = x;
      this.y = y;
      this.status = status;
      this.iterations = iterations;
      this.primalResidual = prim;
      this.dualResidual = dual;
    }
  }

  /** Smallest allowed step size. */
  private static final double RHO_MIN = 1e-6;
  /** Largest allowed step size. */
  private static final double RHO_MAX = 1e6;
  /** Equality rows use a step size this many times larger. */
  private static final double RHO_EQ_SCALE = 1e3;
  /** Norms below this are treated as 1 during scaling. */
  private static final double MIN_SCALING = 1e-4;
  /** Largest scaling norm allowed. */
  private static final double MAX_SCALING = 1e4;

  /** Number of variables. */
  private final int n;
  /** Number of constraint rows. */
  private final int m;
  /** Solver settings (private copy). */
  private final Settings settings;

  /** Scaled cost matrix c * D P D. */
  private final double[][] pS;
  /** Scaled constraint matrix E A D. */
  private final double[][] aS;
  /** Variable scaling D (diagonal). */
  private final double[] dScale;
  /** Constraint scaling E (diagonal). */
  private final double[] eScale;
  /** Cost scaling c. */
  private final double cScale;

  /** Current ADMM step size. */
  private double rho;
  /** Step size for each constraint row. */
  private final double[] rhoVec;
  /** Cholesky factor of K = P + sigma I + A^T diag(rho) A. */
  private double[][] kktChol;
  /** Which rows are equalities (lower == upper), from the last solve. */
  private final boolean[] isEquality;
  /** Which rows are unbounded on both sides, from the last solve. */
  private final boolean[] isFree;

  /** Primal iterate (scaled). */
  private final double[] x;
  /** Constraint-value iterate (scaled). */
  private final double[] z;
  /** Dual iterate (scaled). */
  private final double[] y;

  /** Work vector: scaled linear cost. */
  private final double[] qS;
  /** Work vector: scaled lower bounds. */
  private final double[] lS;
  /** Work vector: scaled upper bounds. */
  private final double[] uS;
  /** Work vector: unrelaxed primal step. */
  private final double[] xTilde;
  /** Work vector: unrelaxed constraint-value step. */
  private final double[] zTilde;
  /** Work vector: linear-system right-hand side. */
  private final double[] rhs;
  /** Work vector of length n. */
  private final double[] workN;
  /** Second work vector of length n. */
  private final double[] workN2;
  /** Work vector of length m. */
  private final double[] workM;

  /** Whether bounds have been seen at least once (the first solve must factorize). */
  private boolean lastBoundsInitialized = false;

  /**
   * Creates a solver for a fixed P and A.
   *
   * @param p symmetric positive semidefinite n by n cost matrix
   * @param a m by n constraint matrix (m may be 0)
   * @param settings solver settings (copied)
   */
  public QPSolver(double[][] p, double[][] a, Settings settings) {
    this.settings = settings.copy();
    this.n = p.length;
    this.m = a.length;
    for (double[] row : a) {
      if (row.length != n) {
        throw new IllegalArgumentException("A must have " + n + " columns");
      }
    }

    double[][] pWork = DenseMath.copy(p);
    double[][] aWork = DenseMath.copy(a);
    dScale = new double[n];
    eScale = new double[m];
    Arrays.fill(dScale, 1.0);
    Arrays.fill(eScale, 1.0);
    double c = 1.0;

    // Modified Ruiz equilibration (as in OSQP)
    double[] dTemp = new double[n];
    double[] eTemp = new double[m];
    for (int iter = 0; iter < this.settings.scalingIterations; iter++) {
      for (int j = 0; j < n; j++) {
        double norm = 0.0;
        for (int i = 0; i < n; i++) {
          norm = Math.max(norm, Math.abs(pWork[i][j]));
        }
        for (int i = 0; i < m; i++) {
          norm = Math.max(norm, Math.abs(aWork[i][j]));
        }
        dTemp[j] = 1.0 / Math.sqrt(limitScaling(norm));
      }
      for (int i = 0; i < m; i++) {
        double norm = 0.0;
        for (int j = 0; j < n; j++) {
          norm = Math.max(norm, Math.abs(aWork[i][j]));
        }
        eTemp[i] = 1.0 / Math.sqrt(limitScaling(norm));
      }
      for (int i = 0; i < n; i++) {
        for (int j = 0; j < n; j++) {
          pWork[i][j] *= dTemp[i] * dTemp[j];
        }
      }
      for (int i = 0; i < m; i++) {
        for (int j = 0; j < n; j++) {
          aWork[i][j] *= eTemp[i] * dTemp[j];
        }
      }
      for (int j = 0; j < n; j++) {
        dScale[j] *= dTemp[j];
      }
      for (int i = 0; i < m; i++) {
        eScale[i] *= eTemp[i];
      }
      // Cost scaling: normalize the average column norm of P
      double meanColNorm = 0.0;
      for (int j = 0; j < n; j++) {
        double norm = 0.0;
        for (int i = 0; i < n; i++) {
          norm = Math.max(norm, Math.abs(pWork[i][j]));
        }
        meanColNorm += norm;
      }
      meanColNorm /= Math.max(1, n);
      double cTemp = 1.0 / limitScaling(meanColNorm);
      for (double[] row : pWork) {
        for (int j = 0; j < n; j++) {
          row[j] *= cTemp;
        }
      }
      c *= cTemp;
    }
    this.pS = pWork;
    this.aS = aWork;
    this.cScale = c;

    rho = this.settings.rho;
    rhoVec = new double[m];
    isEquality = new boolean[m];
    isFree = new boolean[m];

    x = new double[n];
    z = new double[m];
    y = new double[m];
    qS = new double[n];
    lS = new double[m];
    uS = new double[m];
    xTilde = new double[n];
    zTilde = new double[m];
    rhs = new double[n];
    workN = new double[n];
    workN2 = new double[n];
    workM = new double[m];
  }

  /**
   * Keeps a scaling norm in a safe range.
   *
   * @param v norm
   * @return 1 for tiny norms, otherwise the norm capped at the maximum
   */
  private static double limitScaling(double v) {
    if (v < MIN_SCALING) {
      return 1.0;
    }
    return Math.min(v, MAX_SCALING);
  }

  /**
   * Returns the number of variables.
   *
   * @return n
   */
  public int numVariables() {
    return n;
  }

  /**
   * Returns the number of constraint rows.
   *
   * @return m
   */
  public int numConstraints() {
    return m;
  }

  /**
   * Sets the primal warm start (unscaled). The constraint value z is set to A x.
   *
   * @param xUnscaled initial guess for the solution
   */
  public void warmStartPrimal(double[] xUnscaled) {
    for (int j = 0; j < n; j++) {
      x[j] = xUnscaled[j] / dScale[j];
    }
    DenseMath.mulInto(aS, x, z);
  }

  /** Clears all warm-start information (iterates and dual variables). */
  public void reset() {
    Arrays.fill(x, 0.0);
    Arrays.fill(z, 0.0);
    Arrays.fill(y, 0.0);
  }

  /**
   * Solves the QP for new q, l, u. Warm-starts from the previous solve (or {@link
   * #warmStartPrimal}).
   *
   * @param q linear cost (length n)
   * @param l constraint lower bounds (length m; use Double.NEGATIVE_INFINITY for none)
   * @param u constraint upper bounds (length m; use Double.POSITIVE_INFINITY for none)
   * @return the solution and solver status
   * @throws IllegalArgumentException if the sizes are wrong or a lower bound exceeds its upper bound
   */
  public Result solve(double[] q, double[] l, double[] u) {
    if (q.length != n || l.length != m || u.length != m) {
      throw new IllegalArgumentException("Dimension mismatch in QP data");
    }
    // Scale vectors
    for (int j = 0; j < n; j++) {
      qS[j] = cScale * dScale[j] * q[j];
    }
    boolean typesChanged = !lastBoundsInitialized;
    for (int i = 0; i < m; i++) {
      if (l[i] > u[i]) {
        throw new IllegalArgumentException("Lower bound exceeds upper bound in row " + i);
      }
      lS[i] = eScale[i] * l[i];
      uS[i] = eScale[i] * u[i];
      boolean eq = Math.abs(l[i] - u[i]) < 1e-9;
      boolean free = Double.isInfinite(l[i]) && Double.isInfinite(u[i]);
      if (eq != isEquality[i] || free != isFree[i]) {
        typesChanged = true;
      }
      isEquality[i] = eq;
      isFree[i] = free;
    }
    lastBoundsInitialized = true;
    if (typesChanged || kktChol == null) {
      updateRhoVector();
      factor();
    }

    double alpha = settings.alpha;
    double sigma = settings.sigma;
    Status status = Status.MAX_ITERATIONS;
    int iter = 0;
    double primRes = Double.NaN;
    double dualRes = Double.NaN;

    for (iter = 1; iter <= settings.maxIterations; iter++) {
      // rhs = sigma x - q + A^T (rho z - y)
      for (int i = 0; i < m; i++) {
        workM[i] = rhoVec[i] * z[i] - y[i];
      }
      DenseMath.mulTransposeInto(aS, workM, rhs);
      for (int j = 0; j < n; j++) {
        rhs[j] += sigma * x[j] - qS[j];
      }
      System.arraycopy(rhs, 0, xTilde, 0, n);
      DenseMath.choleskySolveInPlace(kktChol, xTilde);
      DenseMath.mulInto(aS, xTilde, zTilde);

      for (int j = 0; j < n; j++) {
        x[j] = alpha * xTilde[j] + (1.0 - alpha) * x[j];
      }
      for (int i = 0; i < m; i++) {
        double zRelaxed = alpha * zTilde[i] + (1.0 - alpha) * z[i];
        double zNew = zRelaxed + y[i] / rhoVec[i];
        if (zNew < lS[i]) {
          zNew = lS[i];
        } else if (zNew > uS[i]) {
          zNew = uS[i];
        }
        y[i] += rhoVec[i] * (zRelaxed - zNew);
        z[i] = zNew;
      }

      boolean check = iter % settings.checkInterval == 0 || iter == settings.maxIterations;
      boolean adapt = settings.adaptiveRho && m > 0 && iter % settings.adaptiveRhoInterval == 0;
      if (check || adapt) {
        double[] res = computeResiduals();
        primRes = res[0];
        dualRes = res[1];
        if (check && primRes <= res[2] && dualRes <= res[3]) {
          status = Status.SOLVED;
          break;
        }
        if (adapt) {
          // OSQP rule, using scaled residuals normalized by scaled magnitudes
          double primRel = res[4] / Math.max(res[6], 1e-12);
          double dualRel = res[5] / Math.max(res[7], 1e-12);
          double ratio = Math.sqrt(primRel / Math.max(dualRel, 1e-12));
          double newRho = Math.min(Math.max(rho * ratio, RHO_MIN), RHO_MAX);
          if (newRho > rho * settings.adaptiveRhoTolerance || newRho < rho / settings.adaptiveRhoTolerance) {
            rho = newRho;
            updateRhoVector();
            factor();
          }
        }
      }
    }
    iter = Math.min(iter, settings.maxIterations);

    double[] xOut = new double[n];
    for (int j = 0; j < n; j++) {
      xOut[j] = dScale[j] * x[j];
    }
    double[] yOut = new double[m];
    for (int i = 0; i < m; i++) {
      yOut[i] = eScale[i] * y[i] / cScale;
    }
    return new Result(xOut, yOut, status, iter, primRes, dualRes);
  }

  /**
   * Computes convergence measures for the current iterate.
   *
   * @return {0: primal residual, 1: dual residual, 2: primal tolerance, 3: dual tolerance (all
   *     unscaled), 4: scaled primal residual, 5: scaled dual residual, 6: scaled primal magnitude,
   *     7: scaled dual magnitude}
   */
  private double[] computeResiduals() {
    // Primal: || E^-1 (A x - z) ||
    DenseMath.mulInto(aS, x, workM);
    double prim = 0.0;
    double primS = 0.0;
    double axNorm = 0.0;
    double zNorm = 0.0;
    double axNormS = 0.0;
    double zNormS = 0.0;
    for (int i = 0; i < m; i++) {
      double inv = 1.0 / eScale[i];
      double r = workM[i] - z[i];
      prim = Math.max(prim, Math.abs(r * inv));
      primS = Math.max(primS, Math.abs(r));
      axNorm = Math.max(axNorm, Math.abs(workM[i] * inv));
      zNorm = Math.max(zNorm, Math.abs(z[i] * inv));
      axNormS = Math.max(axNormS, Math.abs(workM[i]));
      zNormS = Math.max(zNormS, Math.abs(z[i]));
    }
    // Dual: (1/c) || D^-1 (P x + q + A^T y) ||
    DenseMath.mulInto(pS, x, workN);
    DenseMath.mulTransposeInto(aS, y, workN2);
    double dual = 0.0;
    double dualS = 0.0;
    double pxNorm = 0.0;
    double atyNorm = 0.0;
    double qNorm = 0.0;
    double pxNormS = 0.0;
    double atyNormS = 0.0;
    double qNormS = 0.0;
    for (int j = 0; j < n; j++) {
      double inv = 1.0 / (dScale[j] * cScale);
      double r = workN[j] + qS[j] + workN2[j];
      dual = Math.max(dual, Math.abs(r * inv));
      dualS = Math.max(dualS, Math.abs(r));
      pxNorm = Math.max(pxNorm, Math.abs(workN[j] * inv));
      atyNorm = Math.max(atyNorm, Math.abs(workN2[j] * inv));
      qNorm = Math.max(qNorm, Math.abs(qS[j] * inv));
      pxNormS = Math.max(pxNormS, Math.abs(workN[j]));
      atyNormS = Math.max(atyNormS, Math.abs(workN2[j]));
      qNormS = Math.max(qNormS, Math.abs(qS[j]));
    }
    double epsPrim = settings.epsAbs + settings.epsRel * Math.max(axNorm, zNorm);
    double epsDual = settings.epsAbs + settings.epsRel * Math.max(pxNorm, Math.max(atyNorm, qNorm));
    return new double[] {
      prim,
      dual,
      epsPrim,
      epsDual,
      primS,
      dualS,
      Math.max(axNormS, zNormS),
      Math.max(pxNormS, Math.max(atyNormS, qNormS))
    };
  }

  /** Sets each row's step size from the current rho and the row type (free, equality, inequality). */
  private void updateRhoVector() {
    for (int i = 0; i < m; i++) {
      if (isFree[i]) {
        rhoVec[i] = RHO_MIN;
      } else if (isEquality[i]) {
        rhoVec[i] = RHO_EQ_SCALE * rho;
      } else {
        rhoVec[i] = rho;
      }
    }
  }

  /** Factorizes K = P + sigma I + A^T diag(rho) A. */
  private void factor() {
    double[][] k = new double[n][n];
    for (int i = 0; i < n; i++) {
      System.arraycopy(pS[i], 0, k[i], 0, n);
      k[i][i] += settings.sigma;
    }
    for (int r = 0; r < m; r++) {
      double[] ar = aS[r];
      double rr = rhoVec[r];
      for (int i = 0; i < n; i++) {
        double ai = ar[i];
        if (ai == 0.0) {
          continue;
        }
        double s = rr * ai;
        double[] ki = k[i];
        for (int j = 0; j < n; j++) {
          ki[j] += s * ar[j];
        }
      }
    }
    kktChol = DenseMath.cholesky(k);
  }
}
