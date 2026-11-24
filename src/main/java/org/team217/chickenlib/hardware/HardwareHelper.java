package org.team217.chickenlib.hardware;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.servohub.ServoHub;
import com.revrobotics.servohub.config.ServoHubConfig;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

/**
 * Applies device configurations with retries. CAN config calls occasionally fail (bus traffic at
 * boot), so each config is attempted up to {@link #MAX_ATTEMPTS} times. If every attempt fails, a
 * persistent error {@link Alert} is shown on the dashboard and the error is reported to the Driver
 * Station.
 *
 * <p>Requires CTRE Phoenix 6 and REVLib.
 */
public final class HardwareHelper {
  /** Static utility class; not instantiable. */
  private HardwareHelper() {}

  /** Attempts per configuration. */
  public static final int MAX_ATTEMPTS = 5;

  /** Failure alerts, kept referenced so they stay on the dashboard for the whole match. */
  private static final List<Alert> FAILURE_ALERTS = new ArrayList<>();

  /**
   * Configures a SPARK MAX (reset safe parameters, persist parameters).
   *
   * @param motor the motor controller
   * @param config configuration to apply
   * @return kOk on success, otherwise the last error
   */
  public static REVLibError configMotor(SparkMax motor, SparkMaxConfig config) {
    return retryRev(
        () -> motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters),
        motor.getDeviceId() + " Motor failed to config.");
  }

  /**
   * Configures a SPARK Flex (reset safe parameters, persist parameters).
   *
   * @param motor the motor controller
   * @param config configuration to apply
   * @return kOk on success, otherwise the last error
   */
  public static REVLibError configMotor(SparkFlex motor, SparkFlexConfig config) {
    return retryRev(
        () -> motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters),
        motor.getDeviceId() + " Motor failed to config.");
  }

  /**
   * Configures a TalonFX (Kraken, Falcon).
   *
   * @param motor the motor controller
   * @param config configuration to apply
   * @return OK on success, otherwise the last error
   */
  public static StatusCode configMotor(TalonFX motor, TalonFXConfiguration config) {
    return retryCtre(() -> motor.getConfigurator().apply(config), motor.getDeviceID() + " Motor failed to config.");
  }

  /**
   * Configures a CANdle LED controller.
   *
   * @param candle the CANdle
   * @param config configuration to apply
   * @return OK on success, otherwise the last error
   */
  public static StatusCode configCANdle(CANdle candle, CANdleConfiguration config) {
    return retryCtre(() -> candle.getConfigurator().apply(config), candle.getDeviceID() + " CANdle failed to config.");
  }

  /**
   * Configures a CANcoder.
   *
   * @param encoder the CANcoder
   * @param config configuration to apply
   * @return OK on success, otherwise the last error
   */
  public static StatusCode configCANcoder(CANcoder encoder, CANcoderConfiguration config) {
    return retryCtre(
        () -> encoder.getConfigurator().apply(config), encoder.getDeviceID() + " CANcoder failed to config.");
  }

  /**
   * Configures a REV Servo Hub (reset safe parameters).
   *
   * @param servoHub the Servo Hub
   * @param config configuration to apply
   * @return kOk on success, otherwise the last error
   */
  public static REVLibError configServoHub(ServoHub servoHub, ServoHubConfig config) {
    return retryRev(
        () -> servoHub.configure(config, ResetMode.kResetSafeParameters),
        servoHub.getDeviceId() + " ServoHub failed to config.");
  }

  /**
   * Retries a REV configuration call.
   *
   * @param attempt one configuration attempt
   * @param failureMessage message to report if every attempt fails
   * @return the last result
   */
  private static REVLibError retryRev(Supplier<REVLibError> attempt, String failureMessage) {
    REVLibError result = REVLibError.kError;
    for (int i = 0; i < MAX_ATTEMPTS; i++) {
      result = attempt.get();
      if (result == REVLibError.kOk) {
        return result;
      }
    }
    reportFailure(failureMessage + " (" + result + ")");
    return result;
  }

  /**
   * Retries a CTRE configuration call.
   *
   * @param attempt one configuration attempt
   * @param failureMessage message to report if every attempt fails
   * @return the last result
   */
  private static StatusCode retryCtre(Supplier<StatusCode> attempt, String failureMessage) {
    StatusCode result = StatusCode.GeneralError;
    for (int i = 0; i < MAX_ATTEMPTS; i++) {
      result = attempt.get();
      if (result.isOK()) {
        return result;
      }
    }
    reportFailure(failureMessage + " (" + result + ")");
    return result;
  }

  /**
   * Shows a persistent error alert and reports the error to the Driver Station.
   *
   * @param message what failed
   */
  private static void reportFailure(String message) {
    Alert alert = new Alert(message, AlertType.kError);
    alert.set(true);
    FAILURE_ALERTS.add(alert);
    DriverStation.reportError(message, false);
  }
}
