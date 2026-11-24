package org.team217.chickenlib.hardware;

import com.playingwithfusion.BattFuelGauge;
import org.littletonrobotics.junction.Logger;

/**
 * Logs battery information from a Playing With Fusion battery fuel gauge to AdvantageKit (under
 * {@code Utilities/BatteryGauge/...}), for monitoring battery health in AdvantageScope.
 *
 * <p>Requires Playing With Fusion and AdvantageKit.
 */
public final class BatteryGauge {
  /** Static utility class; not instantiable. */
  private BatteryGauge() {}

  /**
   * Reads the fuel gauge and logs it. Call once per loop (or less often).
   *
   * @param batteryFuelGauge the fuel gauge connected to the robot
   */
  public static void update(BattFuelGauge batteryFuelGauge) {
    // Current the robot is drawing (A)
    Logger.recordOutput("Utilities/BatteryGauge/current", batteryFuelGauge.getCurrent());
    // Whether the battery is charging or discharging
    Logger.recordOutput("Utilities/BatteryGauge/chargeState", batteryFuelGauge.getBatteryState());
    // Estimated total capacity (Ah)
    Logger.recordOutput("Utilities/BatteryGauge/estimatedCapacity", batteryFuelGauge.getCapacityAh());
    // Charge cycles the battery has gone through
    Logger.recordOutput("Utilities/BatteryGauge/batteryCycles", batteryFuelGauge.getNumCycles());
    // Remaining charge (0-100%)
    Logger.recordOutput("Utilities/BatteryGauge/remainingCharge", batteryFuelGauge.getRemainingChargePct());
    // Battery voltage
    Logger.recordOutput("Utilities/BatteryGauge/voltage", batteryFuelGauge.getVoltage());
  }
}
