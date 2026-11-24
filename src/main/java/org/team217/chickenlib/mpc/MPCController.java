package org.team217.chickenlib.mpc;

/**
 * Safe, robot-ready wrapper around {@link LinearMPC}.
 *
 * <ul>
 *   <li>Runs the disturbance estimator (offset-free tracking) if one is attached.
 *   <li>Checks every solution and switches to a simple fallback controller (for example a
 *       ProfiledPIDController + feedforward) if the solver throws, returns NaN, or ends far from
 *       converged. A mechanism should never go limp because of an optimizer.
 *   <li>Keeps timing statistics so you can log solve times and catch overruns.
 * </ul>
 *
 * <p>Call {@link #calculate} once per loop from the subsystem's periodic(). Not thread-safe.
 */
public final class MPCController {

  /** A simple controller used when the MPC result can't be trusted. */
  @FunctionalInterface
  public interface Fallback {
    /**
     * @param measuredState state now
     * @param referenceNow reference state for the current step
     * @return inputs to apply (same units as the MPC inputs)
     */
    double[] calculate(double[] measuredState, double[] referenceNow);
  }

  /** What to apply this loop and why. */
  public static final class Output {
    /** Inputs to apply this loop (already clamped to the input limits by the MPC). */
    public final double[] input;
    /** True if the fallback controller produced this output. */
    public final boolean usedFallback;
    /** The MPC solution (null if the solver threw). */
    public final MPCSolution solution;
    /** Short description of why the fallback was used, or "ok". */
    public final String reason;

    /**
     * Creates an output.
     *
     * @param input inputs to apply
     * @param usedFallback whether the fallback produced the inputs
     * @param solution the MPC solution, or null
     * @param reason why the fallback was used, or "ok"
     */
    Output(double[] input, boolean usedFallback, MPCSolution solution, String reason) {
      this.input = input;
      this.usedFallback = usedFallback;
      this.solution = solution;
      this.reason = reason;
    }

    /**
     * Returns one input to apply this loop.
     *
     * @param i input index
     * @return input i (e.g. volts)
     */
    public double input(int i) {
      return input[i];
    }
  }

  /** The controller being wrapped. */
  private final LinearMPC mpc;
  /** Controller used when the MPC result can't be trusted. */
  private final Fallback fallback;
  /** Optional disturbance estimator, or null. */
  private InputDisturbanceEstimator estimator;
  /** Largest primal residual accepted from an unconverged solve. */
  private double maxAcceptableResidual = 0.5;
  /** Solve time above which an overrun is counted, in seconds. */
  private double solveTimeBudgetSeconds = 0.010;

  /** Input applied last loop, or null. */
  private double[] lastApplied;
  /** Number of loops that used the fallback. */
  private int fallbackCount;
  /** Number of solves that took longer than the budget. */
  private int overrunCount;
  /** Duration of the last solve, in seconds. */
  private double lastSolveTime;
  /** Longest solve so far, in seconds. */
  private double maxSolveTime;

  /**
   * Wraps an MPC with a fallback controller.
   *
   * @param mpc the configured controller
   * @param fallback simple controller used when the MPC result can't be trusted
   */
  public MPCController(LinearMPC mpc, Fallback fallback) {
    this.mpc = mpc;
    this.fallback = fallback;
  }

  /**
   * Attaches a disturbance estimator for offset-free tracking (recommended).
   *
   * @param disturbanceEstimator estimator built from the same MPC
   * @return this controller
   */
  public MPCController withDisturbanceEstimator(InputDisturbanceEstimator disturbanceEstimator) {
    this.estimator = disturbanceEstimator;
    return this;
  }

  /**
   * Sets when an unconverged solve is rejected: if the solver hits its iteration cap with a primal
   * residual (constraint error, in the constraint's units, e.g. volts) above this, the fallback is
   * used. Default 0.5.
   *
   * @param residual largest acceptable residual
   * @return this controller
   */
  public MPCController withMaxAcceptableResidual(double residual) {
    this.maxAcceptableResidual = residual;
    return this;
  }

  /**
   * Sets the solve time above which an overrun is counted (statistics only). Default 10 ms.
   *
   * @param seconds time budget in seconds
   * @return this controller
   */
  public MPCController withSolveTimeBudget(double seconds) {
    this.solveTimeBudgetSeconds = seconds;
    return this;
  }

  /**
   * Computes the input for this loop, tracking a constant reference state.
   *
   * @param measuredState state now
   * @param reference reference state
   * @return what to apply and whether the fallback was used
   */
  public Output calculate(double[] measuredState, double[] reference) {
    return calculate(measuredState, new double[][] {reference});
  }

  /**
   * Computes the input for this loop.
   *
   * @param measuredState state now
   * @param referenceTrajectory reference states for steps 0..N (fewer rows are padded with the
   *     last row). A trajectory from a motion profile gives the MPC "preview".
   * @return what to apply and whether the fallback was used
   */
  public Output calculate(double[] measuredState, double[][] referenceTrajectory) {
    double[] d = estimator == null ? null : estimator.update(measuredState, lastApplied);
    MPCSolution sol = null;
    String reason;
    try {
      sol = mpc.solve(measuredState, referenceTrajectory, null, lastApplied, d);
      lastSolveTime = sol.solveTimeSeconds;
      maxSolveTime = Math.max(maxSolveTime, lastSolveTime);
      if (lastSolveTime > solveTimeBudgetSeconds) {
        overrunCount++;
      }
      reason = validate(sol);
    } catch (RuntimeException e) {
      reason = "solver exception: " + e.getMessage();
    }

    double[] u;
    boolean usedFallback = !"ok".equals(reason);
    if (usedFallback) {
      fallbackCount++;
      u = fallback.calculate(measuredState, referenceTrajectory[0]);
      mpc.reset();
    } else {
      u = sol.firstInput();
    }
    lastApplied = u.clone();
    return new Output(u, usedFallback, sol, reason);
  }

  /**
   * Checks a solution before it's used.
   *
   * @param sol the solution
   * @return "ok", or the reason it can't be trusted
   */
  private String validate(MPCSolution sol) {
    for (double v : sol.inputs[0]) {
      if (!Double.isFinite(v)) {
        return "non-finite input";
      }
    }
    if (!sol.converged() && !(sol.primalResidual <= maxAcceptableResidual)) {
      return "not converged (residual " + sol.primalResidual + ")";
    }
    return "ok";
  }

  /**
   * Call when the mechanism is disabled or the MPC is not in control (e.g. manual mode), so stale
   * history isn't used when it resumes.
   */
  public void reset() {
    mpc.reset();
    lastApplied = null;
    if (estimator != null) {
      estimator.reset();
    }
  }

  /**
   * Tells the controller what was actually applied when something else was in control.
   *
   * @param input input that was applied, or null if unknown
   */
  public void setLastAppliedInput(double[] input) {
    lastApplied = input == null ? null : input.clone();
  }

  /**
   * Returns the wrapped controller.
   *
   * @return the MPC
   */
  public LinearMPC mpc() {
    return mpc;
  }

  /**
   * Returns the current disturbance estimate.
   *
   * @return the estimate (copy), or null if no estimator is attached
   */
  public double[] disturbanceEstimate() {
    return estimator == null ? null : estimator.estimate();
  }

  /**
   * Returns how many loops used the fallback.
   *
   * @return the fallback count
   */
  public int fallbackCount() {
    return fallbackCount;
  }

  /**
   * Returns how many solves took longer than the solve time budget.
   *
   * @return the overrun count
   */
  public int overrunCount() {
    return overrunCount;
  }

  /**
   * Returns how long the last solve took.
   *
   * @return the last solve time in seconds
   */
  public double lastSolveTimeSeconds() {
    return lastSolveTime;
  }

  /**
   * Returns the longest solve so far.
   *
   * @return the maximum solve time in seconds
   */
  public double maxSolveTimeSeconds() {
    return maxSolveTime;
  }
}
