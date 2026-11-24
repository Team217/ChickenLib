package org.team217.chickenlib.mpc.wpilib;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.Num;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import org.team217.chickenlib.mpc.LinearMPC;
import org.team217.chickenlib.mpc.MPCModels;

/** Bridges between WPILib's math classes and the MPC library. */
public final class MPCWpilib {
  /** Static utility class; not instantiable. */
  private MPCWpilib() {}

  /**
   * Starts an MPC builder from any continuous-time WPILib {@link LinearSystem}, for example one
   * from {@code LinearSystemId.identifyPositionSystem(kV, kA)}, {@code
   * LinearSystemId.createElevatorSystem(...)}, or {@code LinearSystemId.createDCMotorSystem(...)}.
   *
   * <p>WPILib systems have no constant term, so for an elevator use {@link MPCModels#position}
   * (which includes kG) or pass gravity via {@link #fromLinearSystem(LinearSystem, double[],
   * double)}.
   *
   * @param <S> number of states
   * @param <I> number of inputs
   * @param <O> number of outputs
   * @param system continuous-time system
   * @param dtSeconds control period in seconds
   * @return a builder for configuring the controller
   */
  public static <S extends Num, I extends Num, O extends Num> LinearMPC.Builder fromLinearSystem(
      LinearSystem<S, I, O> system, double dtSeconds) {
    return fromLinearSystem(system, null, dtSeconds);
  }

  /**
   * Same as {@link #fromLinearSystem(LinearSystem, double)} with a constant continuous-time term
   * added to the state derivative (e.g. {0, -kG / kA} for gravity on an elevator).
   *
   * @param <S> number of states
   * @param <I> number of inputs
   * @param <O> number of outputs
   * @param system continuous-time system
   * @param constantTerm constant added to the state derivative (length = states), or null
   * @param dtSeconds control period in seconds
   * @return a builder for configuring the controller
   */
  public static <S extends Num, I extends Num, O extends Num> LinearMPC.Builder fromLinearSystem(
      LinearSystem<S, I, O> system, double[] constantTerm, double dtSeconds) {
    return LinearMPC.fromContinuous(toArray(system.getA()), toArray(system.getB()), constantTerm, dtSeconds);
  }

  /**
   * Adds a stator current limit using WPILib motor data.
   *
   * @param builder builder to modify (input 0 must be volts)
   * @param velocityStateIndex index of the mechanism velocity state
   * @param oneMotor motor model for ONE motor, e.g. {@code DCMotor.getKrakenX60(1)}
   * @param motorRadiansPerMechanismUnit motor shaft radians per 1 unit of mechanism position. For
   *     a pivot in radians with a 50:1 reduction this is 50; for an elevator in meters it is
   *     gearRatio / drumRadiusMeters; for a flywheel in rotations/s it is 2*pi*gearRatio.
   * @param maxStatorCurrentAmpsPerMotor current limit per motor
   * @return the same builder
   */
  public static LinearMPC.Builder addCurrentLimit(
      LinearMPC.Builder builder,
      int velocityStateIndex,
      DCMotor oneMotor,
      double motorRadiansPerMechanismUnit,
      double maxStatorCurrentAmpsPerMotor) {
    double backEmf = motorRadiansPerMechanismUnit / oneMotor.KvRadPerSecPerVolt;
    return MPCModels.addCurrentLimit(
        builder, velocityStateIndex, backEmf, oneMotor.rOhms, maxStatorCurrentAmpsPerMotor);
  }

  /**
   * Back-EMF in volts per unit of mechanism velocity for the given motor and gearing. Sanity check:
   * this should be close to (a bit below) your SysId kV. If it's very different, the gearing or
   * units are wrong and the current limit will be wrong too.
   *
   * @param oneMotor motor model for ONE motor
   * @param motorRadiansPerMechanismUnit motor shaft radians per 1 unit of mechanism position
   * @return back-EMF volts per unit of mechanism velocity
   */
  public static double backEmfPerUnit(DCMotor oneMotor, double motorRadiansPerMechanismUnit) {
    return motorRadiansPerMechanismUnit / oneMotor.KvRadPerSecPerVolt;
  }

  /**
   * Copies a WPILib matrix into a row-major array.
   *
   * @param m matrix to copy
   * @return the matrix as {@code double[rows][cols]}
   */
  public static double[][] toArray(Matrix<?, ?> m) {
    double[][] out = new double[m.getNumRows()][m.getNumCols()];
    for (int i = 0; i < out.length; i++) {
      for (int j = 0; j < out[i].length; j++) {
        out[i][j] = m.get(i, j);
      }
    }
    return out;
  }
}
