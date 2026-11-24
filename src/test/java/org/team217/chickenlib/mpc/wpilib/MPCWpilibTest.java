package org.team217.chickenlib.mpc.wpilib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import org.junit.jupiter.api.Test;
import org.team217.chickenlib.mpc.InputDisturbanceEstimator;
import org.team217.chickenlib.mpc.LinearMPC;
import org.team217.chickenlib.mpc.MPCController;
import org.team217.chickenlib.mpc.MPCModels;
import org.team217.chickenlib.mpc.SimPlants;

/** Checks the WPILib bridge classes against WPILib's own math. */
class MPCWpilibTest {

  /** A model from WPILib's LinearSystemId matches the built-in model exactly. */
  @Test
  void linearSystemIdMatchesBuiltInModel() {
    LinearMPC fromWpilib = MPCWpilib.fromLinearSystem(LinearSystemId.identifyPositionSystem(3.0, 0.15), 0.02).build();
    LinearMPC fromModels = MPCModels.position(3.0, 0.15, 0.0, 0.02).build();
    for (int i = 0; i < 2; i++) {
      for (int j = 0; j < 2; j++) {
        assertEquals(fromModels.discreteA()[i][j], fromWpilib.discreteA()[i][j], 1e-12);
      }
      assertEquals(fromModels.discreteB()[i][0], fromWpilib.discreteB()[i][0], 1e-12);
    }
  }

  /** Back-EMF computed from DCMotor data and gearing matches the expected kV. */
  @Test
  void backEmfFromDcMotorIsConsistentWithKv() {
    // Kraken X60, 4:1 on a 1" drum: back-EMF should be close to a SysId kV of ~3 V per m/s
    double backEmf = MPCWpilib.backEmfPerUnit(DCMotor.getKrakenX60(1), 4.0 / 0.0254);
    assertEquals(3.0, backEmf, 0.1);
  }

  /** Elevator with WPILib's TrapezoidProfile and a Kraken current limit settles with small overshoot. */
  @Test
  void elevatorWithTrapezoidProfileAndKrakenCurrentLimit() {
    LinearMPC.Builder b =
        MPCModels.position(3.0, 0.15, 0.4, 0.02)
            .horizon(25)
            .stateTolerances(0.01, 0.2)
            .inputTolerances(12)
            .inputRateTolerances(3)
            .stateLimits(MPCModels.POSITION, 0.0, 1.2)
            .stateLimits(MPCModels.VELOCITY, -2.0, 2.0);
    MPCWpilib.addCurrentLimit(b, MPCModels.VELOCITY, DCMotor.getKrakenX60(1), 4.0 / 0.0254, 80.0);
    LinearMPC mpc = b.build();
    MPCController ctrl =
        new MPCController(mpc, (x, r) -> new double[] {0})
            .withDisturbanceEstimator(new InputDisturbanceEstimator(mpc, 0.1, 3.0));
    ProfileReference profile = new ProfileReference(new TrapezoidProfile.Constraints(1.8, 8.0), 0.02, 25);
    profile.reset(0, 0);
    double[] x = {0, 0};
    double overshoot = 0;
    for (int step = 0; step < 100; step++) {
      double[][] ref = profile.next(1.0, 0.0);
      double u = SimPlants.clamp12(ctrl.calculate(x, ref).input(0) + 0.12 * Math.signum(ref[1][1]));
      x = SimPlants.position(x, u, 3.1, 0.165, 0.5, 0.15, false);
      overshoot = Math.max(overshoot, x[0] - 1.0);
    }
    assertEquals(1.0, x[0], 0.003);
    assertTrue(overshoot < 0.01, "overshoot " + overshoot);
    assertEquals(0, ctrl.fallbackCount());
    assertTrue(profile.isFinished(1.0, 1e-3));
  }
}
