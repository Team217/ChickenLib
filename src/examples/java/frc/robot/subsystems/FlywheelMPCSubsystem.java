package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.team217.chickenlib.mpc.LinearMPC;
import org.team217.chickenlib.mpc.MPCController;
import org.team217.chickenlib.mpc.MPCModels;
import org.team217.chickenlib.mpc.wpilib.MPCMechanism;
import org.team217.chickenlib.mpc.wpilib.MPCWpilib;

/**
 * Flywheel controlled by MPC: spins up as fast as the current limit allows and holds speed with no
 * steady-state error. Units: rotations/second, volts.
 */
public class FlywheelMPCSubsystem extends SubsystemBase {
  /** Hardware interface: velocity in rotations/second, voltage output. */
  public interface FlywheelIO {
    /**
     * Reads the flywheel speed.
     *
     * @return speed in rotations per second
     */
    double getVelocityRps();

    /**
     * Applies a voltage to the motor(s).
     *
     * @param volts voltage, -12 to 12
     */
    void setVoltage(double volts);
  }

  /** SysId static friction (V). */
  private static final double kS = 0.10;
  /** SysId velocity gain (V per rps). */
  private static final double kV = 0.12;
  /** SysId acceleration gain (V per rps/s). */
  private static final double kA = 0.015;
  /** Motor-to-flywheel reduction. */
  private static final double GEAR_RATIO = 1.0;
  /** Stator current limit per motor (A). */
  private static final double CURRENT_LIMIT = 60.0;
  /** Control period (s). */
  private static final double DT = 0.02;
  /** MPC horizon (steps). */
  private static final int HORIZON = 20;
  /** How close counts as "at speed" (rps). */
  private static final double AT_SPEED_TOLERANCE = 1.0;

  /** Hardware interface. */
  private final FlywheelIO io;
  /** MPC with estimator, fallback and logging. */
  private final MPCMechanism mpc;
  /** Target speed (rps); 0 = off. */
  private double targetRps = 0.0;

  /**
   * Creates the flywheel.
   *
   * @param io hardware interface (real motors or simulation)
   */
  public FlywheelMPCSubsystem(FlywheelIO io) {
    this.io = io;
    LinearMPC.Builder builder =
        MPCModels.velocity(kV, kA, DT)
            .horizon(HORIZON)
            .stateTolerances(1.0) // 1 rps
            .inputTolerances(12.0)
            .inputLimits(0.0, 12.0); // never drive the shooter backwards
    // Mechanism rotations -> motor radians: 2*pi*gearRatio
    MPCWpilib.addCurrentLimit(
        builder, MPCModels.FLYWHEEL_VELOCITY, DCMotor.getKrakenX60(1), 2 * Math.PI * GEAR_RATIO, CURRENT_LIMIT);

    // Fallback: plain feedforward + proportional
    MPCController.Fallback fallback =
        (x, ref) -> new double[] {MathUtil.clamp(kV * ref[0] + 0.5 * (ref[0] - x[0]), 0, 12)};
    mpc = new MPCMechanism("Flywheel", builder.build(), fallback, 0.1, 2.0);
  }

  /** Runs the MPC each loop while a speed is requested; otherwise coasts. */
  @Override
  public void periodic() {
    if (DriverStation.isDisabled() || targetRps <= 0.0) {
      mpc.disable();
      io.setVoltage(0.0);
      return;
    }
    double volts = mpc.calculate(new double[] {io.getVelocityRps()}, new double[] {targetRps})[0];
    io.setVoltage(MathUtil.clamp(volts + kS, 0.0, 12.0));
  }

  /**
   * Spins to a speed and keeps it there until interrupted, then coasts.
   *
   * @param rps target speed in rotations per second
   * @return the command
   */
  public Command spinAt(double rps) {
    return startEnd(() -> targetRps = rps, () -> targetRps = 0.0).withName("Flywheel " + rps + " rps");
  }

  /**
   * Returns whether the flywheel is at its target speed.
   *
   * @return true when spinning and within tolerance of the target
   */
  public boolean atSpeed() {
    return targetRps > 0 && Math.abs(io.getVelocityRps() - targetRps) < AT_SPEED_TOLERANCE;
  }
}
