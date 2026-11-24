package frc.robot.subsystems;

/**
 * Hardware interface for a [position, velocity] mechanism (elevator, arm, turret). Keeping the
 * motor-vendor code behind an interface keeps the subsystem testable in simulation.
 *
 * <p>Example TalonFX (Phoenix 6) implementation for an elevator in meters:
 *
 * <pre>{@code
 * public class ElevatorIOTalonFX implements PositionMechanismIO {
 *   private final TalonFX motor = new TalonFX(10);
 *   private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
 *   private static final double METERS_PER_ROTATION = 2 * Math.PI * DRUM_RADIUS / GEAR_RATIO;
 *
 *   public double getPosition() { return motor.getPosition().getValueAsDouble() * METERS_PER_ROTATION; }
 *   public double getVelocity() { return motor.getVelocity().getValueAsDouble() * METERS_PER_ROTATION; }
 *   public void setVoltage(double volts) { motor.setControl(voltageRequest.withOutput(volts)); }
 * }
 * }</pre>
 *
 * <p>For a SPARK (REVLib), use the encoder's getPosition()/getVelocity() with conversion factors
 * set in the config, and motor.setVoltage(volts).
 */
public interface PositionMechanismIO {
  /**
   * Reads the mechanism position.
   *
   * @return position in meters or radians
   */
  double getPosition();

  /**
   * Reads the mechanism velocity.
   *
   * @return velocity in meters/s or radians/s
   */
  double getVelocity();

  /**
   * Applies a voltage to the motor(s).
   *
   * @param volts voltage, -12 to 12
   */
  void setVoltage(double volts);
}
