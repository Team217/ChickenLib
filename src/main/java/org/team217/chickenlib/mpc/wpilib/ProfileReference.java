package org.team217.chickenlib.mpc.wpilib;

import edu.wpi.first.math.trajectory.TrapezoidProfile;

/**
 * Generates an MPC reference trajectory (with preview) from a WPILib trapezoid motion profile,
 * for [position, velocity] mechanisms.
 *
 * <p>Works like ProfiledPIDController: an internal setpoint walks along the profile one step per
 * loop. Each call to {@link #next} returns the setpoint now plus the next N profile states, so
 * the MPC can see where the mechanism is supposed to be over its whole horizon. Smooth profiles
 * give much less overshoot than raw step goals when the model isn't perfect.
 */
public final class ProfileReference {
  /** The motion profile. */
  private final TrapezoidProfile profile;
  /** Control period in seconds. */
  private final double dt;
  /** MPC horizon (number of future steps to generate). */
  private final int horizon;
  /** Where the profile is now. */
  private TrapezoidProfile.State setpoint = new TrapezoidProfile.State();

  /**
   * Creates a profile reference generator.
   *
   * @param constraints max velocity and acceleration for the profile (keep a margin below what
   *     the mechanism can actually do so the MPC has authority left to correct errors)
   * @param dtSeconds control period (must match the MPC's dt)
   * @param horizon MPC horizon N
   */
  public ProfileReference(TrapezoidProfile.Constraints constraints, double dtSeconds, int horizon) {
    this.profile = new TrapezoidProfile(constraints);
    this.dt = dtSeconds;
    this.horizon = horizon;
  }

  /**
   * Restarts the profile from a measured state (call when enabling).
   *
   * @param position measured position
   * @param velocity measured velocity
   */
  public void reset(double position, double velocity) {
    setpoint = new TrapezoidProfile.State(position, velocity);
  }

  /**
   * Advances one loop and returns the reference rows [position, velocity] for steps 0..N.
   *
   * @param goalPosition where the mechanism should end up
   * @param goalVelocity velocity at the goal (usually 0)
   * @return N+1 reference rows, starting with the current setpoint
   */
  public double[][] next(double goalPosition, double goalVelocity) {
    TrapezoidProfile.State goal = new TrapezoidProfile.State(goalPosition, goalVelocity);
    double[][] ref = new double[horizon + 1][];
    for (int k = 0; k <= horizon; k++) {
      TrapezoidProfile.State s = k == 0 ? setpoint : profile.calculate(k * dt, setpoint, goal);
      ref[k] = new double[] {s.position, s.velocity};
    }
    setpoint = new TrapezoidProfile.State(ref[1][0], ref[1][1]);
    return ref;
  }

  /**
   * Returns where the profile is now.
   *
   * @return the current profile setpoint
   */
  public TrapezoidProfile.State setpoint() {
    return setpoint;
  }

  /**
   * Returns whether the profile setpoint has reached the goal (and stopped).
   *
   * @param goalPosition the goal position
   * @param tolerance how close counts as reached
   * @return true when the setpoint is at the goal with zero velocity
   */
  public boolean isFinished(double goalPosition, double tolerance) {
    return Math.abs(setpoint.position - goalPosition) < tolerance && Math.abs(setpoint.velocity) < 1e-6;
  }
}
