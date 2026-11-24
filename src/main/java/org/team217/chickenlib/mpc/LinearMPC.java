package org.team217.chickenlib.mpc;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * General linear Model Predictive Controller for any subsystem whose dynamics can be written as
 *
 * <pre>
 *   x[k+1] = A x[k] + B (u[k] + d) + c
 * </pre>
 *
 * where x is the state (e.g. position and velocity), u is the input (usually volts), c is a
 * constant term (e.g. gravity) and d is an optional estimated input disturbance (for
 * offset-free tracking, see {@link InputDisturbanceEstimator}).
 *
 * <p>Every loop, {@link #solve} plans the next N inputs that minimize
 *
 * <pre>
 *   sum_k  (x[k] - r[k])^T Q (x[k] - r[k])          tracking error   (Qf on the last step)
 *        + (u[k] - uRef[k])^T R (u[k] - uRef[k])    control effort
 *        + (u[k] - u[k-1])^T Rd (u[k] - u[k-1])     smoothness
 * </pre>
 *
 * subject to input limits, input rate limits, state limits and any linear constraint on states and
 * inputs (for example a motor current limit). State limits are soft by default: the controller will
 * always produce an answer, and only violates them if it is physically impossible not to (e.g. the
 * mechanism was bumped past a limit).
 *
 * <p>By default uRef is computed automatically from the state reference (the input that would
 * hold the system on the reference), so constant loads like gravity do not cause steady-state
 * error and R only penalizes extra effort.
 *
 * <p>Internally the problem is "condensed": the future states are written in terms of the future
 * inputs, which turns the plan into a small quadratic program (QP) over the inputs alone, solved by
 * {@link QPSolver}. Everything that doesn't depend on the measurement is precomputed once in the
 * constructor, so each {@link #solve} only updates a few vectors.
 *
 * <p>Create one with {@link #fromContinuous} or {@link #fromDiscrete} (or the helpers in {@link
 * MPCModels}), configure it with the builder, then call {@link #solve} every loop. Not thread-safe.
 */
public final class LinearMPC {

  // ---------------------------------------------------------------- construction

  /**
   * Starts a builder from a continuous-time model dx/dt = Ac x + Bc u + cc. The model is converted
   * to discrete time with a zero-order hold over {@code dtSeconds}.
   *
   * @param ac continuous state matrix (nx by nx)
   * @param bc continuous input matrix (nx by nu)
   * @param cc continuous constant term (length nx), or null for none
   * @param dtSeconds control period in seconds (usually 0.02)
   * @return a builder for configuring the controller
   */
  public static Builder fromContinuous(double[][] ac, double[][] bc, double[] cc, double dtSeconds) {
    DenseMath.DiscreteSystem d = DenseMath.discretizeZoh(ac, bc, cc, dtSeconds);
    return new Builder(d.a(), d.b(), d.c(), dtSeconds);
  }

  /**
   * Starts a builder from a discrete-time model x[k+1] = A x + B u + c.
   *
   * @param ad discrete state matrix (nx by nx)
   * @param bd discrete input matrix (nx by nu)
   * @param cd discrete constant term (length nx), or null for none
   * @param dtSeconds the control period the model was discretized at, in seconds
   * @return a builder for configuring the controller
   */
  public static Builder fromDiscrete(double[][] ad, double[][] bd, double[] cd, double dtSeconds) {
    return new Builder(ad, bd, cd, dtSeconds);
  }

  /** Configuration builder. Every method returns this builder for chaining. */
  public static final class Builder {
    /** Discrete state matrix. */
    private final double[][] a;
    /** Discrete input matrix. */
    private final double[][] b;
    /** Discrete constant term. */
    private final double[] c;
    /** Control period in seconds. */
    private final double dt;
    /** Number of states. */
    private final int nx;
    /** Number of inputs. */
    private final int nu;

    /** Number of steps to plan ahead. */
    private int horizon = 25;
    /** Diagonal state weights. */
    private double[] q;
    /** Diagonal terminal state weights, or null to derive them from {@link #q}. */
    private double[] qf;
    /** Multiplier applied to {@link #q} for the terminal step when {@link #qf} isn't set. */
    private double terminalMultiplier = 1.0;
    /** Diagonal input weights. */
    private double[] r;
    /** Diagonal input-change (smoothness) weights. */
    private double[] rd;
    /** Lower input limits. */
    private double[] uMin;
    /** Upper input limits. */
    private double[] uMax;
    /** Maximum input change per step, or null for no rate limit. */
    private double[] duMax;
    /** Whether the input reference is computed from the state reference. */
    private boolean autoInputReference = true;
    /** Linear cost per unit of soft-constraint violation, per step. */
    private double softLinearPenalty = 1e4;
    /** Quadratic cost per unit squared of soft-constraint violation, per step. */
    private double softQuadraticPenalty = 1e3;
    /** QP solver settings. */
    private QPSolver.Settings settings = new QPSolver.Settings();
    /** State limits added so far. */
    private final List<StateLimit> stateLimits = new ArrayList<>();
    /** General linear constraints added so far. */
    private final List<GeneralConstraint> generalConstraints = new ArrayList<>();

    /**
     * Creates a builder with default settings: Q = 1, R = 1e-6, no smoothness weight, no limits.
     *
     * @param a discrete state matrix
     * @param b discrete input matrix
     * @param c discrete constant term, or null
     * @param dt control period in seconds
     */
    private Builder(double[][] a, double[][] b, double[] c, double dt) {
      this.nx = a.length;
      this.nu = b[0].length;
      if (b.length != nx) {
        throw new IllegalArgumentException("B must have " + nx + " rows");
      }
      for (double[] row : a) {
        if (row.length != nx) {
          throw new IllegalArgumentException("A must be square");
        }
      }
      this.a = DenseMath.copy(a);
      this.b = DenseMath.copy(b);
      this.c = c == null ? new double[nx] : c.clone();
      this.dt = dt;
      q = new double[nx];
      Arrays.fill(q, 1.0);
      r = new double[nu];
      Arrays.fill(r, 1e-6);
      rd = new double[nu];
      uMin = new double[nu];
      uMax = new double[nu];
      Arrays.fill(uMin, Double.NEGATIVE_INFINITY);
      Arrays.fill(uMax, Double.POSITIVE_INFINITY);
    }

    /**
     * Returns the number of states in the model.
     *
     * @return the number of states (nx)
     */
    public int numStates() {
      return nx;
    }

    /**
     * Returns the number of inputs in the model.
     *
     * @return the number of inputs (nu)
     */
    public int numInputs() {
      return nu;
    }

    /**
     * Sets how many steps to look ahead (default 25). Horizon time = steps * dt.
     *
     * @param steps number of steps, at least 1
     * @return this builder
     */
    public Builder horizon(int steps) {
      if (steps < 1) {
        throw new IllegalArgumentException("Horizon must be >= 1");
      }
      horizon = steps;
      return this;
    }

    /**
     * Sets the diagonal state tracking weights Q. Larger = track that state harder.
     *
     * @param weights one weight per state
     * @return this builder
     */
    public Builder stateWeights(double... weights) {
      q = checkLength(weights, nx, "state weights").clone();
      return this;
    }

    /**
     * Sets state weights with Bryson's rule (same as WPILib LQR): weight = 1 / tolerance^2, where
     * tolerance is the error you'd consider "large" for that state.
     *
     * @param tolerances one tolerance per state; Double.POSITIVE_INFINITY means "don't care"
     * @return this builder
     */
    public Builder stateTolerances(double... tolerances) {
      q = bryson(checkLength(tolerances, nx, "state tolerances"));
      return this;
    }

    /**
     * Sets the weights for the final predicted state (default: same as Q, times the terminal
     * multiplier).
     *
     * @param weights one weight per state
     * @return this builder
     */
    public Builder terminalStateWeights(double... weights) {
      qf = checkLength(weights, nx, "terminal weights").clone();
      return this;
    }

    /**
     * Multiplies Q for the last step when terminal weights aren't given (default 1). Values above
     * 1 make the controller settle more decisively at the goal.
     *
     * @param multiplier terminal weight multiplier
     * @return this builder
     */
    public Builder terminalWeightMultiplier(double multiplier) {
      terminalMultiplier = multiplier;
      return this;
    }

    /**
     * Sets the diagonal input effort weights R.
     *
     * @param weights one weight per input
     * @return this builder
     */
    public Builder inputWeights(double... weights) {
      r = checkLength(weights, nu, "input weights").clone();
      return this;
    }

    /**
     * Sets input weights with Bryson's rule: weight = 1 / tolerance^2.
     *
     * @param tolerances one tolerance per input (e.g. 12 volts)
     * @return this builder
     */
    public Builder inputTolerances(double... tolerances) {
      r = bryson(checkLength(tolerances, nu, "input tolerances"));
      return this;
    }

    /**
     * Sets diagonal weights on the change of each input between steps (smoothness).
     *
     * @param weights one weight per input
     * @return this builder
     */
    public Builder inputRateWeights(double... weights) {
      rd = checkLength(weights, nu, "input rate weights").clone();
      return this;
    }

    /**
     * Sets input-change weights with Bryson's rule: weight = 1 / tolerance^2.
     *
     * @param tolerances per-step input change you'd consider large, one per input (e.g. 3 volts)
     * @return this builder
     */
    public Builder inputRateTolerances(double... tolerances) {
      rd = bryson(checkLength(tolerances, nu, "input rate tolerances"));
      return this;
    }

    /**
     * Sets hard limits on each input.
     *
     * @param min lower limit per input (e.g. -12 volts)
     * @param max upper limit per input (e.g. 12 volts)
     * @return this builder
     */
    public Builder inputLimits(double[] min, double[] max) {
      uMin = checkLength(min, nu, "input min").clone();
      uMax = checkLength(max, nu, "input max").clone();
      return this;
    }

    /**
     * Sets the same hard limits for every input.
     *
     * @param min lower limit
     * @param max upper limit
     * @return this builder
     */
    public Builder inputLimits(double min, double max) {
      Arrays.fill(uMin, min);
      Arrays.fill(uMax, max);
      return this;
    }

    /**
     * Sets a hard limit on how much each input may change per step (symmetric).
     *
     * @param maxChangePerStep largest allowed change per step, one per input
     * @return this builder
     */
    public Builder inputRateLimits(double... maxChangePerStep) {
      duMax = checkLength(maxChangePerStep, nu, "input rate limits").clone();
      return this;
    }

    /**
     * Adds soft limits on one state (e.g. elevator travel, velocity cap).
     *
     * @param stateIndex which state to limit
     * @param min lower limit (Double.NEGATIVE_INFINITY for none)
     * @param max upper limit (Double.POSITIVE_INFINITY for none)
     * @return this builder
     */
    public Builder stateLimits(int stateIndex, double min, double max) {
      return stateLimits(stateIndex, min, max, true);
    }

    /**
     * Adds limits on one state.
     *
     * @param stateIndex which state to limit
     * @param min lower limit (Double.NEGATIVE_INFINITY for none)
     * @param max upper limit (Double.POSITIVE_INFINITY for none)
     * @param soft true if the limit may be violated (at high cost) when unavoidable
     * @return this builder
     */
    public Builder stateLimits(int stateIndex, double min, double max, boolean soft) {
      if (stateIndex < 0 || stateIndex >= nx) {
        throw new IllegalArgumentException("Bad state index " + stateIndex);
      }
      stateLimits.add(new StateLimit(stateIndex, min, max, soft));
      return this;
    }

    /**
     * Adds a general HARD linear constraint applied at every step: lower &lt;= stateCoeffs . x[k] +
     * inputCoeffs . u[k] &lt;= upper. Example: motor current limit |u - kE v| &lt;= I_max R. Use hard
     * constraints only when the controller can always satisfy them (constraints that include the
     * input usually can); otherwise use the soft version.
     *
     * @param stateCoeffs coefficient on each state
     * @param inputCoeffs coefficient on each input
     * @param lower lower bound (Double.NEGATIVE_INFINITY for none)
     * @param upper upper bound (Double.POSITIVE_INFINITY for none)
     * @return this builder
     */
    public Builder linearConstraint(double[] stateCoeffs, double[] inputCoeffs, double lower, double upper) {
      return linearConstraint(stateCoeffs, inputCoeffs, lower, upper, false);
    }

    /**
     * Adds a general linear constraint applied at every step: lower &lt;= stateCoeffs . x[k] +
     * inputCoeffs . u[k] &lt;= upper.
     *
     * @param stateCoeffs coefficient on each state
     * @param inputCoeffs coefficient on each input
     * @param lower lower bound (Double.NEGATIVE_INFINITY for none)
     * @param upper upper bound (Double.POSITIVE_INFINITY for none)
     * @param soft true if it may be violated (at high cost) when unavoidable, e.g. a constraint on
     *     states only that a disturbance could push past
     * @return this builder
     */
    public Builder linearConstraint(
        double[] stateCoeffs, double[] inputCoeffs, double lower, double upper, boolean soft) {
      generalConstraints.add(
          new GeneralConstraint(
              checkLength(stateCoeffs, nx, "state coefficients").clone(),
              checkLength(inputCoeffs, nu, "input coefficients").clone(),
              lower,
              upper,
              soft));
      return this;
    }

    /**
     * Sets the cost of violating soft constraints, per horizon step: linear * violation + quadratic
     * * violation^2. The linear part should be large enough that limits are respected whenever
     * possible. Defaults: 1e4, 1e3. References are automatically clamped inside state limits, so
     * the controller is never asked to track a point outside them.
     *
     * @param linear linear penalty per unit of violation
     * @param quadratic quadratic penalty per unit squared of violation
     * @return this builder
     */
    public Builder softConstraintPenalty(double linear, double quadratic) {
      softLinearPenalty = linear;
      softQuadraticPenalty = quadratic;
      return this;
    }

    /**
     * Chooses how the input reference is found. If true (default), it's computed from the state
     * reference as the input that keeps the system on the reference (handles gravity and velocity
     * feedforward). If false, it's whatever is passed to solve(), or zero.
     *
     * @param enabled whether to compute the input reference automatically
     * @return this builder
     */
    public Builder autoInputReference(boolean enabled) {
      autoInputReference = enabled;
      return this;
    }

    /**
     * Sets the QP solver settings (iteration cap, tolerances). The settings are copied.
     *
     * @param solverSettings settings to use
     * @return this builder
     */
    public Builder solverSettings(QPSolver.Settings solverSettings) {
      settings = solverSettings.copy();
      return this;
    }

    /**
     * Builds the controller. This precomputes all the prediction and cost matrices, so do it once
     * at startup, not every loop.
     *
     * @return the configured controller
     */
    public LinearMPC build() {
      return new LinearMPC(this);
    }

    /**
     * Checks an array's length.
     *
     * @param v array to check
     * @param len required length
     * @param name name used in the error message
     * @return the same array
     * @throws IllegalArgumentException if the array is null or the wrong length
     */
    private static double[] checkLength(double[] v, int len, String name) {
      if (v == null || v.length != len) {
        throw new IllegalArgumentException(name + " must have length " + len);
      }
      return v;
    }

    /**
     * Converts tolerances to weights with Bryson's rule.
     *
     * @param tol tolerances (infinite = weight 0)
     * @return weights 1 / tol^2
     */
    private static double[] bryson(double[] tol) {
      double[] w = new double[tol.length];
      for (int i = 0; i < tol.length; i++) {
        w[i] = Double.isInfinite(tol[i]) ? 0.0 : 1.0 / (tol[i] * tol[i]);
      }
      return w;
    }
  }

  /**
   * A limit on one state.
   *
   * @param index which state
   * @param min lower limit
   * @param max upper limit
   * @param soft whether the limit may be violated when unavoidable
   */
  private record StateLimit(int index, double min, double max, boolean soft) {}

  /**
   * A linear constraint lower &lt;= cx . x + cu . u &lt;= upper.
   *
   * @param cx coefficients on the states
   * @param cu coefficients on the inputs
   * @param lower lower bound
   * @param upper upper bound
   * @param soft whether the constraint may be violated when unavoidable
   */
  private record GeneralConstraint(double[] cx, double[] cu, double lower, double upper, boolean soft) {}

  /**
   * One QP constraint row: {@code lo <= a.z + gx.x0 + gu.uPrev + gd.d + gc <= hi}. Only {@code a} is
   * fixed in the QP; the other terms move the bounds each solve.
   */
  private static final class Row {
    /** Coefficients on the QP variables (inputs over the horizon, then slacks). */
    final double[] a;
    /** Coefficients on the measured state. */
    final double[] gx;
    /** Coefficients on the previously applied input. */
    final double[] gu;
    /** Coefficients on the input disturbance. */
    final double[] gd;
    /** Constant offset. */
    double gc;
    /** Lower bound. */
    final double lo;
    /** Upper bound. */
    final double hi;

    /**
     * Creates an all-zero row with the given bounds.
     *
     * @param n number of QP variables
     * @param nx number of states
     * @param nu number of inputs
     * @param lo lower bound
     * @param hi upper bound
     */
    Row(int n, int nx, int nu, double lo, double hi) {
      a = new double[n];
      gx = new double[nx];
      gu = new double[nu];
      gd = new double[nu];
      this.lo = lo;
      this.hi = hi;
    }
  }

  // ---------------------------------------------------------------- fields

  /** Number of states. */
  private final int nx;
  /** Number of inputs. */
  private final int nu;
  /** Number of steps planned ahead. */
  private final int horizon;
  /** Control period in seconds. */
  private final double dt;
  /** Discrete state matrix. */
  private final double[][] a;
  /** Discrete input matrix. */
  private final double[][] b;
  /** Discrete constant term. */
  private final double[] c;
  /** Diagonal input weights. */
  private final double[] r;
  /** Diagonal input-change weights. */
  private final double[] rd;
  /** Lower input limits. */
  private final double[] uMin;
  /** Upper input limits. */
  private final double[] uMax;
  /** Whether the input reference is computed from the state reference. */
  private final boolean autoInputReference;
  /** Least-squares inverse of B, (B^T B)^-1 B^T, or null if B is rank deficient. */
  private final double[][] bPinv;

  /** Number of input variables: horizon * nu. */
  private final int nU;
  /** Number of slack variables (one per soft constraint). */
  private final int nSlack;
  /** Total number of QP variables. */
  private final int nVar;

  /** Condensed prediction X = Sx x0 + Su U + Sc + Sb d (stacked x[1..N]): the Su matrix. */
  private final double[][] su;
  /** Condensed prediction: the Sx matrix (effect of the measured state). */
  private final double[][] sx;
  /** Condensed prediction: the Sc vector (effect of the constant term). */
  private final double[] sc;
  /** Condensed prediction: the Sb matrix (effect of the input disturbance). */
  private final double[][] sb;
  /** Precomputed Su^T Qbar, used to build the linear cost term each solve. */
  private final double[][] m1;

  /** Linear penalty for each slack variable. */
  private final double[] slackPenalty;
  /** Lower clamp for references (from the state limits). */
  private final double[] refMin;
  /** Upper clamp for references (from the state limits). */
  private final double[] refMax;
  /** All QP constraint rows. */
  private final Row[] rows;
  /** The QP solver (holds the factorized problem). */
  private final QPSolver qp;

  /** Work buffer: QP linear cost. */
  private final double[] qVec;
  /** Work buffer: QP lower bounds. */
  private final double[] lVec;
  /** Work buffer: QP upper bounds. */
  private final double[] uVec;
  /** Work buffer: predicted tracking error with zero inputs. */
  private final double[] eVec;
  /** Work buffer: warm-start guess. */
  private final double[] warm;
  /** Last QP solution (for warm starting), or null. */
  private double[] lastSolution;

  /**
   * Builds the condensed QP from the builder's settings.
   *
   * @param bld the configured builder
   */
  private LinearMPC(Builder bld) {
    nx = bld.nx;
    nu = bld.nu;
    horizon = bld.horizon;
    dt = bld.dt;
    a = bld.a;
    b = bld.b;
    c = bld.c;
    r = bld.r;
    rd = bld.rd;
    uMin = bld.uMin;
    uMax = bld.uMax;
    autoInputReference = bld.autoInputReference;
    refMin = new double[nx];
    refMax = new double[nx];
    Arrays.fill(refMin, Double.NEGATIVE_INFINITY);
    Arrays.fill(refMax, Double.POSITIVE_INFINITY);
    for (StateLimit lim : bld.stateLimits) {
      refMin[lim.index()] = Math.max(refMin[lim.index()], lim.min());
      refMax[lim.index()] = Math.min(refMax[lim.index()], lim.max());
    }
    for (int i = 0; i < nu; i++) {
      if (uMin[i] > uMax[i]) {
        throw new IllegalArgumentException("Input min > max for input " + i);
      }
    }

    double[] q = bld.q;
    double[] qf = bld.qf;
    if (qf == null) {
      qf = q.clone();
      for (int i = 0; i < nx; i++) {
        qf[i] *= bld.terminalMultiplier;
      }
    }

    bPinv = pseudoInverse(b);

    // ---- slack variable bookkeeping
    int slackCount = 0;
    int[] stateLimitSlack = new int[bld.stateLimits.size()];
    for (int i = 0; i < bld.stateLimits.size(); i++) {
      stateLimitSlack[i] = bld.stateLimits.get(i).soft() ? slackCount++ : -1;
    }
    int[] generalSlack = new int[bld.generalConstraints.size()];
    for (int i = 0; i < bld.generalConstraints.size(); i++) {
      generalSlack[i] = bld.generalConstraints.get(i).soft() ? slackCount++ : -1;
    }
    nU = horizon * nu;
    nSlack = slackCount;
    nVar = nU + nSlack;
    // Each slack is shared by every step of the horizon, so its penalty scales with the horizon
    slackPenalty = new double[nSlack];
    Arrays.fill(slackPenalty, bld.softLinearPenalty * horizon);

    // ---- prediction matrices
    double[][][] aPow = new double[horizon + 1][][];
    aPow[0] = DenseMath.identity(nx);
    for (int k = 1; k <= horizon; k++) {
      aPow[k] = DenseMath.mul(a, aPow[k - 1]);
    }
    su = new double[horizon * nx][nU];
    sx = new double[horizon * nx][nx];
    sc = new double[horizon * nx];
    sb = new double[horizon * nx][nu];
    double[] cAcc = new double[nx];
    double[][] bAcc = new double[nx][nu];
    for (int k = 1; k <= horizon; k++) {
      // x[k] block
      int row0 = (k - 1) * nx;
      for (int j = 0; j < k; j++) {
        double[][] blk = DenseMath.mul(aPow[k - 1 - j], b);
        for (int i = 0; i < nx; i++) {
          System.arraycopy(blk[i], 0, su[row0 + i], j * nu, nu);
        }
      }
      for (int i = 0; i < nx; i++) {
        System.arraycopy(aPow[k][i], 0, sx[row0 + i], 0, nx);
      }
      cAcc = add(DenseMath.mul(a, cAcc), c);
      bAcc = DenseMath.add(DenseMath.mul(a, bAcc), b);
      for (int i = 0; i < nx; i++) {
        sc[row0 + i] = cAcc[i];
        System.arraycopy(bAcc[i], 0, sb[row0 + i], 0, nu);
      }
    }

    // ---- cost: 1/2 z^T P z + q^T z
    double[] qBar = new double[horizon * nx];
    for (int k = 0; k < horizon; k++) {
      double[] w = (k == horizon - 1) ? qf : q;
      System.arraycopy(w, 0, qBar, k * nx, nx);
    }
    m1 = new double[nU][horizon * nx];
    for (int i = 0; i < nU; i++) {
      for (int j = 0; j < horizon * nx; j++) {
        m1[i][j] = su[j][i] * qBar[j];
      }
    }
    double[][] p = new double[nVar][nVar];
    double[][] h = DenseMath.mul(m1, su);
    for (int i = 0; i < nU; i++) {
      for (int j = 0; j < nU; j++) {
        p[i][j] = 2.0 * h[i][j];
      }
    }
    for (int k = 0; k < horizon; k++) {
      for (int i = 0; i < nu; i++) {
        int idx = k * nu + i;
        p[idx][idx] += 2.0 * r[i];
        // Rate penalty: (u_k - u_{k-1})^2 terms
        p[idx][idx] += 2.0 * rd[i] * (k < horizon - 1 ? 2.0 : 1.0);
        if (k < horizon - 1) {
          int next = (k + 1) * nu + i;
          p[idx][next] -= 2.0 * rd[i];
          p[next][idx] -= 2.0 * rd[i];
        }
      }
    }
    for (int s = 0; s < nSlack; s++) {
      p[nU + s][nU + s] = 2.0 * bld.softQuadraticPenalty * horizon;
    }

    // ---- constraints
    List<Row> rowList = new ArrayList<>();
    // Input limits
    for (int k = 0; k < horizon; k++) {
      for (int i = 0; i < nu; i++) {
        if (Double.isFinite(uMin[i]) || Double.isFinite(uMax[i])) {
          Row row = new Row(nVar, nx, nu, uMin[i], uMax[i]);
          row.a[k * nu + i] = 1.0;
          rowList.add(row);
        }
      }
    }
    // Input rate limits
    if (bld.duMax != null) {
      for (int k = 0; k < horizon; k++) {
        for (int i = 0; i < nu; i++) {
          Row row = new Row(nVar, nx, nu, -bld.duMax[i], bld.duMax[i]);
          row.a[k * nu + i] = 1.0;
          if (k == 0) {
            row.gu[i] = -1.0;
          } else {
            row.a[(k - 1) * nu + i] = -1.0;
          }
          rowList.add(row);
        }
      }
    }
    // State limits (on predicted x[1..N])
    for (int li = 0; li < bld.stateLimits.size(); li++) {
      StateLimit lim = bld.stateLimits.get(li);
      for (int k = 1; k <= horizon; k++) {
        int pr = (k - 1) * nx + lim.index();
        addConstraintRows(rowList, su[pr], sx[pr], sb[pr], sc[pr], lim.min(), lim.max(), stateLimitSlack[li]);
      }
    }
    // General constraints: cx . x[k] + cu . u[k], k = 0..N-1
    for (int gi = 0; gi < bld.generalConstraints.size(); gi++) {
      GeneralConstraint g = bld.generalConstraints.get(gi);
      boolean hasInput = false;
      for (double v : g.cu()) {
        hasInput |= v != 0.0;
      }
      for (int k = 0; k < horizon; k++) {
        double[] aU = new double[nU];
        double[] gx = new double[nx];
        double[] gd = new double[nu];
        double gc = 0.0;
        if (k == 0) {
          if (!hasInput) {
            continue; // depends only on the measured state: nothing to decide
          }
          System.arraycopy(g.cx(), 0, gx, 0, nx);
        } else {
          int row0 = (k - 1) * nx;
          for (int i = 0; i < nx; i++) {
            double ci = g.cx()[i];
            if (ci == 0.0) {
              continue;
            }
            for (int j = 0; j < nU; j++) {
              aU[j] += ci * su[row0 + i][j];
            }
            for (int j = 0; j < nx; j++) {
              gx[j] += ci * sx[row0 + i][j];
            }
            for (int j = 0; j < nu; j++) {
              gd[j] += ci * sb[row0 + i][j];
            }
            gc += ci * sc[row0 + i];
          }
        }
        for (int i = 0; i < nu; i++) {
          aU[k * nu + i] += g.cu()[i];
        }
        addConstraintRows(rowList, aU, gx, gd, gc, g.lower(), g.upper(), generalSlack[gi]);
      }
    }
    // Slacks are non-negative
    for (int s = 0; s < nSlack; s++) {
      Row row = new Row(nVar, nx, nu, 0.0, Double.POSITIVE_INFINITY);
      row.a[nU + s] = 1.0;
      rowList.add(row);
    }
    rows = rowList.toArray(new Row[0]);

    double[][] aQp = new double[rows.length][];
    for (int i = 0; i < rows.length; i++) {
      aQp[i] = rows[i].a;
    }
    qp = new QPSolver(p, aQp, bld.settings);

    qVec = new double[nVar];
    lVec = new double[rows.length];
    uVec = new double[rows.length];
    eVec = new double[horizon * nx];
    warm = new double[nVar];
  }

  /**
   * Adds the row(s) for lo &lt;= aU.U + gx.x0 + gd.d + gc &lt;= hi. A hard constraint is one two-sided
   * row; a soft one becomes two one-sided rows sharing a slack variable.
   *
   * @param out list to add the rows to
   * @param aU coefficients on the input variables
   * @param gx coefficients on the measured state
   * @param gd coefficients on the input disturbance
   * @param gc constant offset
   * @param lo lower bound
   * @param hi upper bound
   * @param slackIndex index of the slack variable for a soft constraint, or -1 for hard
   */
  private void addConstraintRows(
      List<Row> out, double[] aU, double[] gx, double[] gd, double gc, double lo, double hi, int slackIndex) {
    if (slackIndex < 0) {
      Row row = new Row(nVar, nx, nu, lo, hi);
      fillRow(row, aU, gx, gd, gc);
      out.add(row);
      return;
    }
    if (Double.isFinite(hi)) {
      Row row = new Row(nVar, nx, nu, Double.NEGATIVE_INFINITY, hi);
      fillRow(row, aU, gx, gd, gc);
      row.a[nU + slackIndex] = -1.0;
      out.add(row);
    }
    if (Double.isFinite(lo)) {
      Row row = new Row(nVar, nx, nu, lo, Double.POSITIVE_INFINITY);
      fillRow(row, aU, gx, gd, gc);
      row.a[nU + slackIndex] = 1.0;
      out.add(row);
    }
  }

  /**
   * Copies coefficients into a row.
   *
   * @param row row to fill
   * @param aU coefficients on the input variables
   * @param gx coefficients on the measured state
   * @param gd coefficients on the input disturbance
   * @param gc constant offset
   */
  private void fillRow(Row row, double[] aU, double[] gx, double[] gd, double gc) {
    System.arraycopy(aU, 0, row.a, 0, nU);
    System.arraycopy(gx, 0, row.gx, 0, nx);
    System.arraycopy(gd, 0, row.gd, 0, nu);
    row.gc = gc;
  }

  // ---------------------------------------------------------------- solving

  /**
   * Plans the next N inputs toward a constant state reference (e.g. a goal position with zero
   * velocity).
   *
   * @param x0 measured state now
   * @param constantReference the reference state for every step
   * @return the plan
   */
  public MPCSolution solve(double[] x0, double[] constantReference) {
    return solve(x0, new double[][] {constantReference}, null, null, null);
  }

  /**
   * Plans the next N inputs.
   *
   * @param x0 measured state now
   * @param stateReference reference states r[k] for k = 0..N (rows); fewer rows are padded with
   *     the last row, so a single row means a constant reference. Row 0 is the reference "now".
   * @param inputReference optional input references (N rows, padded the same way). Ignored when
   *     auto input reference is enabled. Null = zero.
   * @param previousInput the input applied last loop (for rate limits/weights). Null = zero.
   * @param inputDisturbance estimated constant input disturbance d (null = none). See {@link
   *     InputDisturbanceEstimator}.
   * @return the plan: inputs, predicted states, and solver status
   */
  public MPCSolution solve(
      double[] x0,
      double[][] stateReference,
      double[][] inputReference,
      double[] previousInput,
      double[] inputDisturbance) {
    long start = System.nanoTime();
    if (x0.length != nx) {
      throw new IllegalArgumentException("x0 must have length " + nx);
    }
    if (stateReference == null || stateReference.length == 0) {
      throw new IllegalArgumentException("Need at least one reference row");
    }
    // Pad to N+1 rows and clamp inside the state limits
    double[][] ref = new double[horizon + 1][nx];
    for (int k = 0; k <= horizon; k++) {
      double[] src = stateReference[Math.min(k, stateReference.length - 1)];
      if (src.length != nx) {
        throw new IllegalArgumentException("Reference rows must have length " + nx);
      }
      for (int i = 0; i < nx; i++) {
        ref[k][i] = Math.max(refMin[i], Math.min(refMax[i], src[i]));
      }
    }
    stateReference = ref;
    double[] uPrev = previousInput == null ? new double[nu] : clampInputs(previousInput.clone());
    double[] d = inputDisturbance == null ? new double[nu] : inputDisturbance;

    // ---- linear cost term
    // e = Sx x0 + Sc + Sb d - rBar
    for (int row = 0; row < horizon * nx; row++) {
      int k = row / nx + 1;
      int i = row % nx;
      double v = sc[row] - refRow(stateReference, k)[i];
      double[] sxr = sx[row];
      for (int j = 0; j < nx; j++) {
        v += sxr[j] * x0[j];
      }
      double[] sbr = sb[row];
      for (int j = 0; j < nu; j++) {
        v += sbr[j] * d[j];
      }
      eVec[row] = v;
    }
    Arrays.fill(qVec, 0.0);
    for (int i = 0; i < nU; i++) {
      double s = 0.0;
      double[] mi = m1[i];
      for (int j = 0; j < horizon * nx; j++) {
        s += mi[j] * eVec[j];
      }
      qVec[i] = 2.0 * s;
    }
    for (int k = 0; k < horizon; k++) {
      double[] uRef = inputRef(k, stateReference, inputReference, d);
      for (int i = 0; i < nu; i++) {
        qVec[k * nu + i] -= 2.0 * r[i] * uRef[i];
      }
    }
    for (int i = 0; i < nu; i++) {
      qVec[i] -= 2.0 * rd[i] * uPrev[i];
    }
    for (int s = 0; s < nSlack; s++) {
      qVec[nU + s] = slackPenalty[s];
    }

    // ---- bounds
    for (int ri = 0; ri < rows.length; ri++) {
      Row row = rows[ri];
      double off = row.gc + DenseMath.dot(row.gx, x0) + DenseMath.dot(row.gu, uPrev) + DenseMath.dot(row.gd, d);
      lVec[ri] = row.lo - off;
      uVec[ri] = row.hi - off;
    }

    // ---- warm start: shift last plan by one step
    if (lastSolution != null) {
      for (int k = 0; k < horizon; k++) {
        int src = Math.min(k + 1, horizon - 1);
        System.arraycopy(lastSolution, src * nu, warm, k * nu, nu);
      }
      System.arraycopy(lastSolution, nU, warm, nU, nSlack);
      qp.warmStartPrimal(warm);
    }

    QPSolver.Result res = qp.solve(qVec, lVec, uVec);
    lastSolution = res.x;

    // ---- unpack
    double[][] inputs = new double[horizon][nu];
    for (int k = 0; k < horizon; k++) {
      for (int i = 0; i < nu; i++) {
        inputs[k][i] = res.x[k * nu + i];
      }
      clampInputs(inputs[k]);
    }
    double[][] states = new double[horizon + 1][];
    states[0] = x0.clone();
    for (int k = 0; k < horizon; k++) {
      double[] xn = DenseMath.mul(a, states[k]);
      for (int i = 0; i < nx; i++) {
        double bu = 0.0;
        for (int j = 0; j < nu; j++) {
          bu += b[i][j] * (inputs[k][j] + d[j]);
        }
        xn[i] += bu + c[i];
      }
      states[k + 1] = xn;
    }
    double maxSlack = 0.0;
    for (int s = 0; s < nSlack; s++) {
      maxSlack = Math.max(maxSlack, res.x[nU + s]);
    }
    double elapsed = (System.nanoTime() - start) * 1e-9;
    return new MPCSolution(
        inputs, states, res.status, res.iterations, elapsed, maxSlack, res.primalResidual, res.dualResidual);
  }

  /** Forgets the previous plan (call when re-enabling or after a big jump in state). */
  public void reset() {
    lastSolution = null;
    qp.reset();
  }

  /**
   * Returns reference row k, or the last row if k is past the end.
   *
   * @param ref reference rows
   * @param k step index
   * @return the reference for step k
   */
  private double[] refRow(double[][] ref, int k) {
    return ref[Math.min(k, ref.length - 1)];
  }

  /**
   * Returns the input reference for step k: either the input that keeps the system on the state
   * reference (auto mode), or the caller's input reference.
   *
   * @param k step index
   * @param stateRef state reference rows
   * @param inputRef caller's input reference rows, or null
   * @param d input disturbance estimate
   * @return the input reference for step k
   */
  private double[] inputRef(int k, double[][] stateRef, double[][] inputRef, double[] d) {
    if (autoInputReference && bPinv != null) {
      // u such that r[k+1] = A r[k] + B (u + d) + c  (least squares)
      double[] rk = refRow(stateRef, k);
      double[] rk1 = refRow(stateRef, k + 1);
      double[] resid = new double[nx];
      for (int i = 0; i < nx; i++) {
        double v = rk1[i] - c[i];
        for (int j = 0; j < nx; j++) {
          v -= a[i][j] * rk[j];
        }
        resid[i] = v;
      }
      double[] u = DenseMath.mul(bPinv, resid);
      for (int i = 0; i < nu; i++) {
        u[i] -= d[i];
      }
      return u;
    }
    if (inputRef == null || inputRef.length == 0) {
      return new double[nu];
    }
    return inputRef[Math.min(k, inputRef.length - 1)];
  }

  /**
   * Clamps inputs to the input limits, in place.
   *
   * @param u inputs to clamp (modified)
   * @return the same array
   */
  private double[] clampInputs(double[] u) {
    for (int i = 0; i < nu; i++) {
      u[i] = Math.max(uMin[i], Math.min(uMax[i], u[i]));
    }
    return u;
  }

  /**
   * Adds two vectors.
   *
   * @param x first vector
   * @param y second vector (same length)
   * @return x + y (new array)
   */
  private static double[] add(double[] x, double[] y) {
    double[] z = new double[x.length];
    for (int i = 0; i < x.length; i++) {
      z[i] = x[i] + y[i];
    }
    return z;
  }

  /**
   * Least-squares inverse of B.
   *
   * @param b input matrix
   * @return (B^T B)^-1 B^T, or null if B^T B is not invertible
   */
  private static double[][] pseudoInverse(double[][] b) {
    double[][] bt = DenseMath.transpose(b);
    double[][] btb = DenseMath.mul(bt, b);
    try {
      return DenseMath.mul(DenseMath.inverseSpd(btb), bt);
    } catch (IllegalArgumentException e) {
      return null;
    }
  }

  // ---------------------------------------------------------------- accessors

  /**
   * Returns the number of states in the model.
   *
   * @return the number of states (nx)
   */
  public int numStates() {
    return nx;
  }

  /**
   * Returns the number of inputs in the model.
   *
   * @return the number of inputs (nu)
   */
  public int numInputs() {
    return nu;
  }

  /**
   * Returns the number of steps planned ahead.
   *
   * @return the horizon N
   */
  public int horizon() {
    return horizon;
  }

  /**
   * Returns the control period the model was discretized at.
   *
   * @return the control period in seconds
   */
  public double dtSeconds() {
    return dt;
  }

  /**
   * Returns the number of QP decision variables (inputs over the horizon plus slacks).
   *
   * @return the number of QP variables
   */
  public int numVariables() {
    return nVar;
  }

  /**
   * Returns the number of QP constraint rows.
   *
   * @return the number of constraint rows
   */
  public int numConstraintRows() {
    return rows.length;
  }

  /**
   * Returns the discrete state matrix.
   *
   * @return a copy of A
   */
  public double[][] discreteA() {
    return DenseMath.copy(a);
  }

  /**
   * Returns the discrete input matrix.
   *
   * @return a copy of B
   */
  public double[][] discreteB() {
    return DenseMath.copy(b);
  }

  /**
   * Returns the discrete constant term.
   *
   * @return a copy of c
   */
  public double[] discreteC() {
    return c.clone();
  }
}
