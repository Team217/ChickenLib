// Copyright (c) 2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package org.team217.chickenlib.logging;

import edu.wpi.first.wpilibj.Timer;
import org.littletonrobotics.junction.Logger;

/**
 * Logs how long parts of the robot loop take, to find slow code.
 *
 * <pre>{@code
 * LoggedTracer.reset();            // start of robotPeriodic()
 * CommandScheduler.getInstance().run();
 * LoggedTracer.record("Commands"); // logs Utilities/LoggedTracer/CommandsMS
 * }</pre>
 *
 * <p>Requires AdvantageKit.
 */
public final class LoggedTracer {
  /** Static utility class; not instantiable. */
  private LoggedTracer() {}

  /** FPGA time of the last reset or record, in seconds. */
  private static double startTime = -1.0;

  /** Reset the clock. */
  public static void reset() {
    startTime = Timer.getFPGATimestamp();
  }

  /**
   * Save the time elapsed since the last reset or record.
   *
   * @param epochName name for this section; logged as Utilities/LoggedTracer/(name)MS
   */
  public static void record(String epochName) {
    double now = Timer.getFPGATimestamp();
    Logger.recordOutput("Utilities/LoggedTracer/" + epochName + "MS", (now - startTime) * 1000.0);
    startTime = now;
  }
}
