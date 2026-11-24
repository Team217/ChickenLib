package org.team217.chickenlib.mpc.wpilib;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import org.team217.chickenlib.mpc.InputDisturbanceEstimator;
import org.team217.chickenlib.mpc.LinearMPC;
import org.team217.chickenlib.mpc.MPCController;

/**
 * Everything a subsystem needs to run MPC, in one object: the controller, the disturbance
 * estimator (offset-free tracking), the fallback controller, enable/disable handling and logging
 * to NetworkTables under {@code <name>/MPC/...}.
 *
 * <p>Typical use inside a subsystem's periodic():
 *
 * <pre>{@code
 * double[] x = {io.getPosition(), io.getVelocity()};
 * double volts = mechanism.calculate(x, reference)[0];
 * io.setVoltage(volts + kS * Math.signum(reference[1][1]));
 * }</pre>
 *
 * and call {@link #disable()} whenever the MPC is not in control (robot disabled, manual mode,
 * homing), so stale history isn't used when it takes over again.
 */
public class MPCMechanism {
  /** Prefix for logged values. */
  private final String name;
  /** The safe MPC wrapper. */
  private final MPCController controller;
  /** Whether the MPC was in control last loop. */
  private boolean enabled = false;
  /** Whether to publish values to NetworkTables. */
  private boolean logging = true;

  /**
   * Creates the mechanism controller.
   *
   * @param name prefix for logged values (e.g. "Elevator")
   * @param mpc configured controller
   * @param fallback simple controller used if the MPC result can't be trusted
   * @param estimatorGain disturbance estimator gain (0.1 is a good start; 0 disables it)
   * @param maxDisturbance clamp on the disturbance estimate, in input units (e.g. 3 volts)
   */
  public MPCMechanism(
      String name, LinearMPC mpc, MPCController.Fallback fallback, double estimatorGain, double maxDisturbance) {
    this.name = name;
    this.controller = new MPCController(mpc, fallback);
    if (estimatorGain > 0) {
      controller.withDisturbanceEstimator(new InputDisturbanceEstimator(mpc, estimatorGain, maxDisturbance));
    }
  }

  /**
   * Turns NetworkTables logging on or off (on by default).
   *
   * @param enabled true to publish values under {@code <name>/MPC/...}
   * @return this mechanism
   */
  public MPCMechanism setLogging(boolean enabled) {
    logging = enabled;
    return this;
  }

  /**
   * Runs one control step.
   *
   * @param measuredState state now
   * @param referenceTrajectory reference rows for steps 0..N (one row = constant reference)
   * @return inputs to apply (e.g. volts), not including any separate feedforward such as kS
   */
  public double[] calculate(double[] measuredState, double[][] referenceTrajectory) {
    enabled = true;
    MPCController.Output out = controller.calculate(measuredState, referenceTrajectory);
    if (logging) {
      log(out, referenceTrajectory);
    }
    return out.input;
  }

  /**
   * Runs one control step toward a constant reference.
   *
   * @param measuredState state now
   * @param reference reference state
   * @return inputs to apply (e.g. volts), not including any separate feedforward such as kS
   */
  public double[] calculate(double[] measuredState, double[] reference) {
    return calculate(measuredState, new double[][] {reference});
  }

  /** Call whenever the MPC is not commanding the mechanism; clears its history. */
  public void disable() {
    if (enabled) {
      controller.reset();
      enabled = false;
    }
  }

  /**
   * Returns the underlying controller (for statistics or custom settings).
   *
   * @return the MPC controller
   */
  public MPCController controller() {
    return controller;
  }

  /**
   * Publishes this loop's values to NetworkTables.
   *
   * @param out this loop's output
   * @param ref this loop's reference rows
   */
  private void log(MPCController.Output out, double[][] ref) {
    String p = name + "/MPC/";
    SmartDashboard.putNumber(p + "Input", out.input[0]);
    SmartDashboard.putBoolean(p + "UsingFallback", out.usedFallback);
    SmartDashboard.putString(p + "Status", out.reason);
    SmartDashboard.putNumber(p + "FallbackCount", controller.fallbackCount());
    SmartDashboard.putNumber(p + "SolveTimeMs", controller.lastSolveTimeSeconds() * 1000.0);
    SmartDashboard.putNumber(p + "MaxSolveTimeMs", controller.maxSolveTimeSeconds() * 1000.0);
    SmartDashboard.putNumber(p + "ReferenceNow", ref[0][0]);
    if (out.solution != null) {
      SmartDashboard.putNumber(p + "Iterations", out.solution.iterations);
      SmartDashboard.putNumber(p + "MaxSlack", out.solution.maxSlack);
      SmartDashboard.putNumber(p + "PredictedNext", out.solution.predictedState(1)[0]);
    }
    double[] d = controller.disturbanceEstimate();
    if (d != null) {
      SmartDashboard.putNumber(p + "Disturbance", d[0]);
    }
  }
}
