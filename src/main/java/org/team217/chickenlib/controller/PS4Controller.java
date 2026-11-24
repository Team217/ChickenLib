package org.team217.chickenlib.controller;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj2.command.button.CommandPS4Controller;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * PS4 implementation of {@link Controller}. The L2/R2 triggers report -1..1 on a PS4 controller;
 * they are rescaled to 0..1 so they behave like Xbox triggers.
 *
 * <p>Authors: Dominic Davis and Adam Kausch (Team 217). AJK 01/27/2024: interpolate rear triggers
 * to match Xbox.
 */
public class PS4Controller implements Controller {
  /** Trigger deadband used when none is given (matches the 2026 robot's OperatorConstants). */
  public static final double DEFAULT_TRIGGER_DEADBAND = 0.2;

  /** The underlying WPILib controller. */
  private final CommandPS4Controller controller;
  /** Driver Station port (used to check whether the controller is plugged in). */
  private final int port;
  /** How far a trigger must be pressed (0-1) to count as pressed. */
  private final double triggerDeadband;

  /**
   * Creates a PS4 controller on a Driver Station port with the default trigger deadband.
   *
   * @param port Driver Station port
   */
  public PS4Controller(int port) {
    this(port, DEFAULT_TRIGGER_DEADBAND);
  }

  /**
   * @param port Driver Station port
   * @param triggerDeadband how far a trigger must be pressed (0-1) to count for {@link
   *     #rightTriggerPressed()} / {@link #rightTriggerMin()} and their left equivalents
   */
  public PS4Controller(int port, double triggerDeadband) {
    this.controller = new CommandPS4Controller(port);
    this.port = port;
    this.triggerDeadband = triggerDeadband;
  }

  /**
   * Returns the underlying WPILib controller, for anything this interface doesn't cover.
   *
   * @return the WPILib command controller
   */
  public CommandPS4Controller getWpilibController() {
    return controller;
  }

  /**
   * Converts a PS4 trigger axis to the Xbox range.
   *
   * @param rawAxis PS4 trigger axis, -1 (released) to 1 (pressed)
   * @return 0 (released) to 1 (pressed)
   */
  static double triggerToUnit(double rawAxis) {
    return MathUtil.interpolate(0.0, 1.0, (rawAxis + 1.0) / 2.0);
  }

  @Override
  public double getLeftX() {
    return controller.getLeftX();
  }

  @Override
  public double getLeftY() {
    return controller.getLeftY();
  }

  @Override
  public double getRightX() {
    return controller.getRightX();
  }

  @Override
  public double getRightY() {
    return controller.getRightY();
  }

  @Override
  public double getLeftTriggerAxis() {
    // An unplugged PS4 controller reports 0 (= half pressed after rescaling), so report released
    if (!DriverStation.isJoystickConnected(port)) {
      return 0;
    }
    return triggerToUnit(controller.getL2Axis());
  }

  @Override
  public double getRightTriggerAxis() {
    if (!DriverStation.isJoystickConnected(port)) {
      return 0;
    }
    return triggerToUnit(controller.getR2Axis());
  }

  @Override
  public Trigger rightStick() {
    return controller.R3();
  }

  @Override
  public Trigger rightBumper() {
    return controller.R1();
  }

  @Override
  public boolean rightBumperBool() {
    return controller.getHID().getR1Button();
  }

  @Override
  public Trigger rightTriggerMax() {
    return controller.R2();
  }

  @Override
  public Trigger rightTriggerMin() {
    return new Trigger(this::rightTriggerPressed);
  }

  @Override
  public boolean rightTriggerPressed() {
    return MathUtil.applyDeadband(getRightTriggerAxis(), triggerDeadband) > 0;
  }

  @Override
  public Trigger leftStick() {
    return controller.L3();
  }

  @Override
  public Trigger leftBumper() {
    return controller.L1();
  }

  @Override
  public boolean leftBumperBool() {
    return controller.getHID().getL1Button();
  }

  @Override
  public Trigger leftTriggerMax() {
    return controller.L2();
  }

  @Override
  public Trigger leftTriggerMin() {
    return new Trigger(this::leftTriggerPressed);
  }

  @Override
  public boolean leftTriggerPressed() {
    return MathUtil.applyDeadband(getLeftTriggerAxis(), triggerDeadband) > 0;
  }

  @Override
  public Trigger upButton() {
    return controller.triangle();
  }

  @Override
  public Trigger downButton() {
    return controller.cross();
  }

  @Override
  public Trigger leftButton() {
    return controller.square();
  }

  @Override
  public Trigger rightButton() {
    return controller.circle();
  }

  @Override
  public boolean upButtonBool() {
    return controller.getHID().getTriangleButton();
  }

  @Override
  public boolean downButtonBool() {
    return controller.getHID().getCrossButton();
  }

  @Override
  public boolean leftButtonBool() {
    return controller.getHID().getSquareButton();
  }

  @Override
  public boolean rightButtonBool() {
    return controller.getHID().getCircleButton();
  }

  @Override
  public Trigger logoButton() {
    return controller.PS();
  }

  @Override
  public Trigger shareViewButton() {
    return controller.share();
  }

  @Override
  public Trigger optionsMenuButton() {
    return controller.options();
  }

  @Override
  public Trigger touchpadShareButton() {
    return controller.touchpad();
  }

  @Override
  public Trigger povCenter() {
    return controller.povCenter();
  }

  @Override
  public Trigger povDown() {
    return controller.povDown();
  }

  @Override
  public Trigger povDownLeft() {
    return controller.povDownLeft();
  }

  @Override
  public Trigger povDownRight() {
    return controller.povDownRight();
  }

  @Override
  public Trigger povLeft() {
    return controller.povLeft();
  }

  @Override
  public Trigger povRight() {
    return controller.povRight();
  }

  @Override
  public Trigger povUp() {
    return controller.povUp();
  }

  @Override
  public Trigger povUpLeft() {
    return controller.povUpLeft();
  }

  @Override
  public Trigger povUpRight() {
    return controller.povUpRight();
  }

  @Override
  public void setRumble(RumbleType rumbleType, double output) {
    controller.getHID().setRumble(rumbleType, output);
  }
}
