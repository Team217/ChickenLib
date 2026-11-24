package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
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
 * Arm / pivot controlled by MPC.
 *
 * <p>An arm is nonlinear (gravity torque ~ cos(angle)), so the linear MPC models it like a turret
 * (kG = 0) and the gravity term kG*cos(angle) is added outside as feedforward, exactly like
 * WPILib's ArmFeedforward. The disturbance estimator absorbs whatever the feedforward gets wrong
 * (e.g. a game piece in the claw).
 *
 * <p>Units: radians (0 = horizontal), radians/second, volts.
 */
public class ArmMPCSubsystem extends SubsystemBase {
  /** SysId static friction (V). */
  private static final double kS = 0.10;
  /** SysId gravity at horizontal (V), applied as kG * cos(angle). */
  private static final double kG = 0.60;
  /** SysId velocity gain (V per rad/s). */
  private static final double kV = 1.50;
  /** SysId acceleration gain (V per rad/s^2). */
  private static final double kA = 0.08;

  /** Lowest allowed angle (rad). */
  private static final double MIN_ANGLE = Units.degreesToRadians(-30);
  /** Highest allowed angle (rad). */
  private static final double MAX_ANGLE = Units.degreesToRadians(110);
  /** Motor-to-arm reduction. */
  private static final double GEAR_RATIO = 60.0;
  /** Stator current limit per motor (A). */
  private static final double CURRENT_LIMIT = 60.0;

  /** Control period (s). */
  private static final double DT = 0.02;
  /** MPC horizon (steps). */
  private static final int HORIZON = 25;
  /** How close counts as "at the goal" (rad). */
  private static final double AT_GOAL_TOLERANCE = Units.degreesToRadians(1.0);

  /** Hardware interface. */
  private final PositionMechanismIO io;
  /** MPC with estimator, fallback and logging. */
  private final MPCMechanism mpc;
  /** Motion profile that generates the MPC reference. */
  private final ProfileReference profile =
      new ProfileReference(new TrapezoidProfile.Constraints(4.0, 12.0), DT, HORIZON);
  /** PD controller used only by the fallback. */
  private final PIDController fallbackPid = new PIDController(20.0, 0.0, 0.5);

  /** Target angle (rad). */
  private double goal = 0.0;
  /** Whether the MPC should be controlling the arm. */
  private boolean closedLoop = false;
  /** Whether the MPC was running last loop (to restart the profile when it starts). */
  private boolean wasRunning = false;

  /**
   * Creates the arm.
   *
   * @param io hardware interface (real motors or simulation)
   */
  public ArmMPCSubsystem(PositionMechanismIO io) {
    this.io = io;
    LinearMPC.Builder builder =
        MPCModels.position(kV, kA, 0.0, DT) // kG = 0: gravity handled as feedforward below
            .horizon(HORIZON)
            .stateTolerances(Units.degreesToRadians(1.0), 0.5)
            .inputTolerances(12.0)
            .inputRateTolerances(3.0)
            .stateLimits(MPCModels.POSITION, MIN_ANGLE, MAX_ANGLE)
            .stateLimits(MPCModels.VELOCITY, -5.0, 5.0);
    MPCWpilib.addCurrentLimit(builder, MPCModels.VELOCITY, DCMotor.getKrakenX60(1), GEAR_RATIO, CURRENT_LIMIT);

    MPCController.Fallback fallback =
        (x, ref) -> new double[] {MathUtil.clamp(fallbackPid.calculate(x[0], ref[0]), -12, 12)};
    mpc = new MPCMechanism("Arm", builder.build(), fallback, 0.1, 3.0);
  }

  /** Runs the MPC (plus gravity feedforward) each loop while closed-loop control is active. */
  @Override
  public void periodic() {
    boolean running = closedLoop && DriverStation.isEnabled();
    if (!running) {
      mpc.disable();
      wasRunning = false;
      return;
    }
    if (!wasRunning) {
      profile.reset(io.getPosition(), io.getVelocity());
      wasRunning = true;
    }
    double[][] reference = profile.next(goal, 0.0);
    double angle = io.getPosition();
    double volts = mpc.calculate(new double[] {angle, io.getVelocity()}, reference)[0];

    // Nonlinear parts as feedforward: gravity (cosine) and static friction
    volts += kG * Math.cos(angle) + kS * Math.signum(reference[1][1]);
    io.setVoltage(MathUtil.clamp(volts, -12.0, 12.0));
  }

  /**
   * Moves to an angle and finishes when it gets there.
   *
   * @param angleRadians target angle, 0 = horizontal (clamped to the limits)
   * @return the command
   */
  public Command goTo(double angleRadians) {
    return runOnce(
            () -> {
              goal = MathUtil.clamp(angleRadians, MIN_ANGLE, MAX_ANGLE);
              closedLoop = true;
            })
        .andThen(Commands.waitUntil(this::atGoal))
        .withName("Arm to " + Math.round(Units.radiansToDegrees(angleRadians)) + " deg");
  }

  /**
   * Returns whether the arm has reached its goal.
   *
   * @return true when the profile has finished and the arm is within tolerance
   */
  public boolean atGoal() {
    return Math.abs(io.getPosition() - goal) < AT_GOAL_TOLERANCE && profile.isFinished(goal, 1e-3);
  }
}
