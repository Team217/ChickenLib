package org.team217.chickenlib.controller;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * Xbox implementation of {@link Controller}.
 *
 * <p>Authors: Dominic Davis and Adam Kausch (Team 217).
 */
public class XboxController implements Controller {
  /** Trigger deadband used when none is given (matches the 2026 robot's OperatorConstants). */
  public static final double DEFAULT_TRIGGER_DEADBAND = 0.2;

  /** The underlying WPILib controller. */
  private final CommandXboxController controller;
  /** How far a trigger must be pressed (0-1) to count as pressed. */
  private final double triggerDeadband;

  /**
   * Creates an Xbox controller on a Driver Station port with the default trigger deadband.
   *
   * @param port Driver Station port
   */
  public XboxController(int port) {
    this(port, DEFAULT_TRIGGER_DEADBAND);
  }

  /**
   * @param port Driver Station port
   * @param triggerDeadband how far a trigger must be pressed (0-1) to count for {@link
   *     #rightTriggerPressed()} / {@link #rightTriggerMin()} and their left equivalents
   */
  public XboxController(int port, double triggerDeadband) {
    this.controller = new CommandXboxController(port);
    this.triggerDeadband = triggerDeadband;
  }

  /**
   * Returns the underlying WPILib controller, for anything this interface doesn't cover.
   *
   * @return the WPILib command controller
   */
  public CommandXboxController getWpilibController() {
    return controller;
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
    return controller.getLeftTriggerAxis();
  }

  @Override
  public double getRightTriggerAxis() {
    return controller.getRightTriggerAxis();
  }

  @Override
  public Trigger rightStick() {
    return controller.rightStick();
  }

  @Override
  public Trigger rightBumper() {
    return controller.rightBumper();
  }

  @Override
  public boolean rightBumperBool() {
    return controller.getHID().getRightBumperButton();
  }

  @Override
  public Trigger rightTriggerMax() {
    return controller.rightTrigger();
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
    return controller.leftStick();
  }

  @Override
  public Trigger leftBumper() {
    return controller.leftBumper();
  }

  @Override
  public boolean leftBumperBool() {
    return controller.getHID().getLeftBumperButton();
  }

  @Override
  public Trigger leftTriggerMax() {
    return controller.leftTrigger();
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
    return controller.y();
  }

  @Override
  public Trigger downButton() {
    return controller.a();
  }

  @Override
  public Trigger leftButton() {
    return controller.x();
  }

  @Override
  public Trigger rightButton() {
    return controller.b();
  }

  @Override
  public boolean upButtonBool() {
    return controller.getHID().getYButton();
  }

  @Override
  public boolean downButtonBool() {
    return controller.getHID().getAButton();
  }

  @Override
  public boolean leftButtonBool() {
    return controller.getHID().getXButton();
  }

  @Override
  public boolean rightButtonBool() {
    return controller.getHID().getBButton();
  }

  @Override
  public Trigger logoButton() {
    return new Trigger(() -> false);
  }

  @Override
  public Trigger shareViewButton() {
    return controller.back();
  }

  @Override
  public Trigger optionsMenuButton() {
    return controller.start();
  }

  @Override
  public Trigger touchpadShareButton() {
    return new Trigger(() -> false);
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
