package org.team217.chickenlib.mpc;

/** Result of one {@link LinearMPC#solve} call. */
public final class MPCSolution {
  /** Planned inputs over the horizon: inputs[k][i] is input i at step k (k = 0..N-1). */
  public final double[][] inputs;

  /** Predicted states: states[k][i] is state i at step k (k = 0..N; k = 0 is the measured state). */
  public final double[][] states;

  /** Solver status. MAX_ITERATIONS results are still usable but less precise. */
  public final QPSolver.Status status;

  /** ADMM iterations used. */
  public final int iterations;

  /** Wall-clock time spent in solve(), in seconds. */
  public final double solveTimeSeconds;

  /**
   * Largest soft-constraint slack (how far the plan had to violate a soft limit). 0 means every
   * soft limit is respected. A large value means the system is outside its limits (e.g. it was
   * bumped past a soft stop) and the controller is recovering.
   */
  public final double maxSlack;

  /** Final primal residual (constraint violation of the QP iterate). */
  public final double primalResidual;

  /** Final dual residual (optimality error of the QP iterate). */
  public final double dualResidual;

  /**
   * Creates a solution (built by {@link LinearMPC#solve}).
   *
   * @param inputs planned inputs, one row per step
   * @param states predicted states, one row per step (row 0 = measured)
   * @param status solver outcome
   * @param iterations ADMM iterations used
   * @param solveTimeSeconds time spent solving
   * @param maxSlack largest soft-constraint violation in the plan
   * @param primalResidual final primal residual
   * @param dualResidual final dual residual
   */
  MPCSolution(
      double[][] inputs,
      double[][] states,
      QPSolver.Status status,
      int iterations,
      double solveTimeSeconds,
      double maxSlack,
      double primalResidual,
      double dualResidual) {
    this.inputs = inputs;
    this.states = states;
    this.status = status;
    this.iterations = iterations;
    this.solveTimeSeconds = solveTimeSeconds;
    this.maxSlack = maxSlack;
    this.primalResidual = primalResidual;
    this.dualResidual = dualResidual;
  }

  /**
   * Returns the inputs to apply now.
   *
   * @return a copy of the first planned inputs
   */
  public double[] firstInput() {
    return inputs[0].clone();
  }

  /**
   * Returns one input to apply now.
   *
   * @param i input index
   * @return input i of the first step
   */
  public double firstInput(int i) {
    return inputs[0][i];
  }

  /**
   * Returns the planned inputs for a step in the future. Useful when a solution computed a little
   * while ago is used late, e.g. in {@link AsyncMPC}.
   *
   * @param k step index (clamped to 0..N-1)
   * @return a copy of the inputs planned for step k
   */
  public double[] inputAt(int k) {
    return inputs[Math.max(0, Math.min(k, inputs.length - 1))].clone();
  }

  /**
   * Returns the predicted state some steps ahead.
   *
   * @param k step index (clamped to 0..N; 0 = the measured state)
   * @return a copy of the predicted state at step k
   */
  public double[] predictedState(int k) {
    return states[Math.max(0, Math.min(k, states.length - 1))].clone();
  }

  /**
   * Returns whether the solver converged to tolerance.
   *
   * @return true if the solver converged
   */
  public boolean converged() {
    return status == QPSolver.Status.SOLVED;
  }

  /**
   * Returns the number of planned steps.
   *
   * @return the horizon N
   */
  public int horizon() {
    return inputs.length;
  }
}
