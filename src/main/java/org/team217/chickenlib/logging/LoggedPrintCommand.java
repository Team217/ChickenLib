package org.team217.chickenlib.logging;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import org.littletonrobotics.junction.Logger;

/**
 * Like WPILib's PrintCommand, but the message is also recorded in the AdvantageKit log under
 * {@code Utilities/LoggedPrintCommands/<key>}, so it shows up in log replays. Runs while disabled.
 *
 * <p>Requires AdvantageKit.
 */
public class LoggedPrintCommand extends InstantCommand {
  /** Log table the messages are recorded under. */
  private static final String TABLE_KEY = "Utilities/LoggedPrintCommands";

  /**
   * Creates a command that prints and logs a message under the default key.
   *
   * @param message text to print and log
   */
  public LoggedPrintCommand(String message) {
    this("/Default", message);
  }

  /**
   * Creates a command that prints and logs a message.
   *
   * @param key log key under Utilities/LoggedPrintCommands
   * @param message text to print and log
   */
  public LoggedPrintCommand(String key, String message) {
    super(
        () -> {
          System.out.println(message);
          Logger.recordOutput(TABLE_KEY + "/" + key, message);
        });
  }

  @Override
  public boolean runsWhenDisabled() {
    return true;
  }
}
