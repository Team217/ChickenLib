package org.team217.chickenlib.mpc;

/**
 * Estimates a constant "extra input" d that explains the difference between the model and the
 * real mechanism, so that x[k+1] = A x[k] + B (u[k] + d) + c matches what is measured.
 *
 * <p>Passing d into {@link LinearMPC#solve} gives offset-free tracking: if the real elevator is
 * heavier than the model, or friction is higher, or a game piece adds load, d grows until the
 * steady-state error goes away. This is the MPC equivalent of the integral term in PID, without
 * the windup problems.
 *
 * <p>Call {@link #update} exactly once per control loop, after measuring the state, and pass the
 * MPC input you applied since the previous call (last loop's output: the model's u, not including
 * separate feedforward such as kS static friction compensation). {@link MPCController} does this
 * for you.
 */
public final class InputDisturbanceEstimator {
  /** Discrete state matrix of the model. */
  private final double[][] a;
  /** Discrete input matrix of the model. */
  private final double[][] b;
  /** Discrete constant term of the model. */
  private final double[] c;
  /** Least-squares inverse of B, used to turn a state error into an input error. */
  private final double[][] bPinv;
  /** Fraction of the error absorbed each loop. */
  private final double gain;
  /** Clamp on the estimate's magnitude, per input. */
  private final double maxMagnitude;
  /** Current disturbance estimate. */
  private final double[] d;
  /** State measured at the previous update, or null. */
  private double[] lastState;

  /**
   * Creates an estimator using a controller's model.
   *
   * @param mpc the controller whose model to use
   * @param gain fraction of the error absorbed each loop, 0..1 (0.05 to 0.2 is typical; higher =
   *     faster but noisier)
   * @param maxMagnitude clamp on |d| per input (e.g. 3 volts) so a sensor glitch can't run away
   */
  public InputDisturbanceEstimator(LinearMPC mpc, double gain, double maxMagnitude) {
    this(mpc.discreteA(), mpc.discreteB(), mpc.discreteC(), gain, maxMagnitude);
  }

  /**
   * Creates an estimator from a discrete model x[k+1] = A x + B (u + d) + c.
   *
   * @param a discrete state matrix
   * @param b discrete input matrix (must have full column rank)
   * @param c discrete constant term, or null
   * @param gain fraction of the error absorbed each loop, 0..1
   * @param maxMagnitude clamp on |d| per input
   */
  public InputDisturbanceEstimator(double[][] a, double[][] b, double[] c, double gain, double maxMagnitude) {
    this.a = DenseMath.copy(a);
    this.b = DenseMath.copy(b);
    this.c = c == null ? new double[a.length] : c.clone();
    double[][] bt = DenseMath.transpose(b);
    this.bPinv = DenseMath.mul(DenseMath.inverseSpd(DenseMath.mul(bt, b)), bt);
    this.gain = gain;
    this.maxMagnitude = maxMagnitude;
    this.d = new double[b[0].length];
  }

  /**
   * Updates the estimate.
   *
   * @param measuredState state measured this loop
   * @param appliedInput the MPC input that was applied between the previous call and this one
   *     (i.e. last loop's output; null on the first call or after something else was in control)
   * @return current disturbance estimate (copy)
   */
  public double[] update(double[] measuredState, double[] appliedInput) {
    if (lastState != null && appliedInput != null) {
      // What the model says should have happened since the last measurement
      double[] predicted = DenseMath.mul(a, lastState);
      for (int i = 0; i < predicted.length; i++) {
        double bu = 0.0;
        for (int j = 0; j < d.length; j++) {
          bu += b[i][j] * (appliedInput[j] + d[j]);
        }
        predicted[i] += bu + c[i];
      }
      double[] err = new double[predicted.length];
      for (int i = 0; i < err.length; i++) {
        err[i] = measuredState[i] - predicted[i];
      }
      double[] dd = DenseMath.mul(bPinv, err);
      for (int j = 0; j < d.length; j++) {
        d[j] = Math.max(-maxMagnitude, Math.min(maxMagnitude, d[j] + gain * dd[j]));
      }
    }
    lastState = measuredState.clone();
    return d.clone();
  }

  /**
   * Returns the current estimate without updating it.
   *
   * @return a copy of the disturbance estimate, one value per input
   */
  public double[] estimate() {
    return d.clone();
  }

  /** Clears the estimate and history (e.g. when the mechanism is disabled). */
  public void reset() {
    java.util.Arrays.fill(d, 0.0);
    lastState = null;
  }
}
