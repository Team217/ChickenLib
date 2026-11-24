package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.team217.chickenlib.mpc.LinearMPC;
import org.team217.chickenlib.mpc.MPCController;
import org.team217.chickenlib.mpc.MPCModels;
import org.team217.chickenlib.mpc.wpilib.MPCMechanism;
import org.team217.chickenlib.mpc.wpilib.MPCWpilib;
import org.team217.chickenlib.mpc.wpilib.ProfileReference;

/**
 * Elevator controlled by MPC: follows a trapezoid profile with preview, respects travel, speed
 * and motor current limits, and removes steady-state error with the disturbance estimator.
 *
 * <p>Units: meters, meters/second, volts. Replace the constants with your SysId results.
 */
public class ElevatorMPCSubsystem extends SubsystemBase {
  /** SysId static friction (V). */
  private static final double kS = 0.12;
  /** SysId gravity (V). */
  private static final double kG = 0.40;
  /** SysId velocity gain (V per m/s). */
  private static final double kV = 3.0;
  /** SysId acceleration gain (V per m/s^2). */
  private static final double kA = 0.15;

  /** Lowest allowed height (m). */
  private static final double MIN_HEIGHT = 0.0;
  /** Highest allowed height (m). */
  private static final double MAX_HEIGHT = 1.20;
  /** Speed limit inside the MPC (m/s, soft). */
  private static final double MAX_SPEED = 2.0;
  /** Motor-to-drum reduction (back-EMF = 4 / 0.0254 / Kv ~ 3.0 V per m/s, consistent with kV). */
  private static final double GEAR_RATIO = 4.0;
  /** Drum radius (m). */
  private static final double DRUM_RADIUS = 0.0254;
  /** Stator current limit per motor (A). */
  private static final double CURRENT_LIMIT = 80.0;

  /** Control period (s). */
  private static final double DT = 0.02;
  /** MPC horizon (25 steps = 0.5 s look-ahead). */
  private static final int HORIZON = 25;
  /** How close counts as "at the goal" (m). */
  private static final double AT_GOAL_TOLERANCE = 0.01;

  /** Hardware interface. */
  private final PositionMechanismIO io;
  /** MPC with estimator, fallback and logging. */
  private final MPCMechanism mpc;
  /** Motion profile that generates the MPC reference. */
  private final ProfileReference profile =
      new ProfileReference(new TrapezoidProfile.Constraints(1.8, 8.0), DT, HORIZON);
  /** PD controller used only by the fallback. */
  private final PIDController fallbackPid = new PIDController(30.0, 0.0, 1.0);

  /** Target height (m). */
  private double goal = MIN_HEIGHT;
  /** Whether the MPC should be controlling the elevator. */
  private boolean closedLoop = false;
  /** Whether the MPC was running last loop (to restart the profile when it starts). */
  private boolean wasRunning = false;

  /**
   * Creates the elevator.
   *
   * @param io hardware interface (real motors or simulation)
   */
  public ElevatorMPCSubsystem(PositionMechanismIO io) {
    this.io = io;

    LinearMPC.Builder builder =
        MPCModels.position(kV, kA, kG, DT)
            .horizon(HORIZON)
            .stateTolerances(0.01, 0.2) // 1 cm position, 0.2 m/s velocity
            .inputTolerances(12.0)
            .inputRateTolerances(3.0) // discourage large voltage jumps between loops
            .stateLimits(MPCModels.POSITION, MIN_HEIGHT, MAX_HEIGHT)
            .stateLimits(MPCModels.VELOCITY, -MAX_SPEED, MAX_SPEED);
    MPCWpilib.addCurrentLimit(
        builder, MPCModels.VELOCITY, DCMotor.getKrakenX60(1), GEAR_RATIO / DRUM_RADIUS, CURRENT_LIMIT);

    // Used only if the MPC result can't be trusted: PD on the reference + gravity feedforward
    MPCController.Fallback fallback =
        (x, ref) -> new double[] {MathUtil.clamp(fallbackPid.calculate(x[0], ref[0]) + kG, -12, 12)};

    mpc = new MPCMechanism("Elevator", builder.build(), fallback, 0.1, 3.0);
  }

  /** Runs the MPC each loop while closed-loop control is active. */
  @Override
  public void periodic() {
    boolean running = closedLoop && DriverStation.isEnabled();
    if (!running) {
      mpc.disable();
      wasRunning = false;
      return;
    }
    if (!wasRunning) {
      // Start the profile from where the elevator actually is
      profile.reset(io.getPosition(), io.getVelocity());
      wasRunning = true;
    }

    double[][] reference = profile.next(goal, 0.0);
    double[] state = {io.getPosition(), io.getVelocity()};
    double volts = mpc.calculate(state, reference)[0];

    // Static friction is not in the linear model: add it in the direction of planned motion
    volts += kS * Math.signum(reference[1][1]);
    io.setVoltage(MathUtil.clamp(volts, -12.0, 12.0));
  }

  /**
   * Moves to a height and finishes when it gets there.
   *
   * @param heightMeters target height (clamped to the travel limits)
   * @return the command
   */
  public Command goTo(double heightMeters) {
    return runOnce(
            () -> {
              goal = MathUtil.clamp(heightMeters, MIN_HEIGHT, MAX_HEIGHT);
              closedLoop = true;
            })
        .andThen(Commands.waitUntil(this::atGoal))
        .withName("Elevator to " + heightMeters);
  }

  /**
   * Manual voltage control (e.g. for SysId or homing). The MPC steps aside while it runs.
   *
   * @param volts voltage to apply, read every loop
   * @return the command (sets 0 V when it ends)
   */
  public Command manualVoltage(java.util.function.DoubleSupplier volts) {
    return runEnd(
            () -> {
              closedLoop = false;
              io.setVoltage(volts.getAsDouble());
            },
            () -> io.setVoltage(0.0))
        .withName("Elevator manual");
  }

  /**
   * Returns whether the elevator has reached its goal.
   *
   * @return true when the profile has finished and the elevator is within tolerance
   */
  public boolean atGoal() {
    return Math.abs(io.getPosition() - goal) < AT_GOAL_TOLERANCE && profile.isFinished(goal, 1e-3);
  }
}
