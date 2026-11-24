package org.team217.chickenlib.mpc;

/**
 * Ready-made models for common FRC mechanisms, built directly from SysId gains.
 *
 * <p>All models use volts as the single input (input index 0). Static friction (kS) is not part
 * of the model because it is nonlinear; add {@code kS * Math.signum(velocity)} to the MPC output
 * yourself (see the examples).
 *
 * <table>
 *   <caption>Which model to use</caption>
 *   <tr><th>Mechanism</th><th>Model</th><th>States</th></tr>
 *   <tr><td>Elevator</td><td>{@link #position} with kG</td><td>[position, velocity]</td></tr>
 *   <tr><td>Turret, horizontal slide, drivetrain heading</td><td>{@link #position} with kG = 0</td><td>[position, velocity]</td></tr>
 *   <tr><td>Arm / pivot / wrist</td><td>{@link #position} with kG = 0, plus kG*cos(angle) added as feedforward</td><td>[angle, angular velocity]</td></tr>
 *   <tr><td>Flywheel, roller, intake wheel</td><td>{@link #velocity}</td><td>[velocity]</td></tr>
 * </table>
 */
public final class MPCModels {
  /** Static utility class; not instantiable. */
  private MPCModels() {}

  /** State index of position in {@link #position} models. */
  public static final int POSITION = 0;

  /** State index of velocity in {@link #position} models. */
  public static final int VELOCITY = 1;

  /** State index of velocity in {@link #velocity} models. */
  public static final int FLYWHEEL_VELOCITY = 0;

  /**
   * Position-controlled mechanism: states [position, velocity], input [volts].
   *
   * <pre>
   *   d(position)/dt = velocity
   *   d(velocity)/dt = (volts - kV * velocity - kG) / kA
   * </pre>
   *
   * @param kV volts per unit of velocity (from SysId)
   * @param kA volts per unit of acceleration (from SysId)
   * @param kG constant gravity volts (elevator); 0 for turrets and for arms whose cosine gravity
   *     is handled as feedforward
   * @param dtSeconds control period (usually 0.02)
   * @return a builder with ±12 V input limits and starter weights, ready for more settings
   */
  public static LinearMPC.Builder position(double kV, double kA, double kG, double dtSeconds) {
    checkGains(kV, kA);
    double[][] ac = {{0.0, 1.0}, {0.0, -kV / kA}};
    double[][] bc = {{0.0}, {1.0 / kA}};
    double[] cc = {0.0, -kG / kA};
    return LinearMPC.fromContinuous(ac, bc, cc, dtSeconds)
        .inputLimits(-12.0, 12.0)
        .stateTolerances(0.02, 1.0)
        .inputTolerances(12.0);
  }

  /**
   * Velocity-controlled mechanism (flywheel, roller): states [velocity], input [volts].
   *
   * <pre>
   *   d(velocity)/dt = (volts - kV * velocity) / kA
   * </pre>
   *
   * @param kV volts per unit of velocity (from SysId)
   * @param kA volts per unit of acceleration (from SysId)
   * @param dtSeconds control period (usually 0.02)
   * @return a builder with ±12 V input limits and starter weights, ready for more settings
   */
  public static LinearMPC.Builder velocity(double kV, double kA, double dtSeconds) {
    checkGains(kV, kA);
    double[][] ac = {{-kV / kA}};
    double[][] bc = {{1.0 / kA}};
    return LinearMPC.fromContinuous(ac, bc, null, dtSeconds)
        .inputLimits(-12.0, 12.0)
        .stateTolerances(1.0)
        .inputTolerances(12.0);
  }

  /**
   * Adds a motor (stator) current limit as a hard constraint on input 0.
   *
   * <p>Motor current is approximately (volts - backEmf * velocity) / R, which is linear in the
   * input and the velocity state, so it fits exactly in a linear MPC: |u - kE v| &lt;= I_max * R.
   *
   * <p>It is hard (never traded off against tracking) because it can always be satisfied: the
   * controller can always choose a voltage close to the back-EMF.
   *
   * @param builder builder to modify
   * @param velocityStateIndex index of the mechanism velocity state
   * @param backEmfVoltsPerUnitVelocity kE: volts of back-EMF per unit of mechanism velocity. If
   *     you don't have motor data, SysId's kV is a reasonable approximation.
   * @param resistanceOhms winding resistance of ONE motor (e.g. 12 V / stall current)
   * @param maxCurrentAmpsPerMotor stator current limit per motor
   * @return the same builder
   */
  public static LinearMPC.Builder addCurrentLimit(
      LinearMPC.Builder builder,
      int velocityStateIndex,
      double backEmfVoltsPerUnitVelocity,
      double resistanceOhms,
      double maxCurrentAmpsPerMotor) {
    double[] cx = new double[builder.numStates()];
    cx[velocityStateIndex] = -backEmfVoltsPerUnitVelocity;
    double[] cu = new double[builder.numInputs()];
    cu[0] = 1.0;
    double limit = maxCurrentAmpsPerMotor * resistanceOhms;
    return builder.linearConstraint(cx, cu, -limit, limit, false);
  }

  /**
   * Validates SysId gains.
   *
   * @param kV velocity gain (must be at least 0)
   * @param kA acceleration gain (must be positive)
   * @throws IllegalArgumentException if a gain is invalid
   */
  private static void checkGains(double kV, double kA) {
    if (kA <= 0.0) {
      throw new IllegalArgumentException("kA must be > 0 (got " + kA + ")");
    }
    if (kV < 0.0) {
      throw new IllegalArgumentException("kV must be >= 0 (got " + kV + ")");
    }
  }
}
