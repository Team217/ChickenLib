# ChickenLib utility modules

General-purpose robot utilities, originally from the 2026 robot code's `frc.robot.utilities` folder, cleaned up so they work in any robot project.

**Vendordeps:** ChickenLib doesn't bundle vendor libraries. A module that uses one only works if the robot project has that vendordep installed. Modules you don't use don't need their vendordeps. Nothing loads until you use it.

| Module | Package | Needs these vendordeps |
|---|---|---|
| [Controllers](#controllers) | `org.team217.chickenlib.controller` | none (WPILib only) |
| [Logging](#logging) | `org.team217.chickenlib.logging` | AdvantageKit |
| [Vision](#vision) | `org.team217.chickenlib.vision` | PhotonLib + AdvantageKit (`AprilTagStruct`, `PhotonHelper`: none) |
| [Math](#math) | `org.team217.chickenlib.math` | none |
| [Field](#field) | `org.team217.chickenlib.field` | none |
| [Hardware](#hardware) | `org.team217.chickenlib.hardware` | Phoenix 6 + REVLib (`BatteryGauge`: Playing With Fusion + AdvantageKit) |
| [Dashboard](#dashboard) | `org.team217.chickenlib.dashboard` | none |
| [Auto](#auto) | `org.team217.chickenlib.auto` | PathPlannerLib + AdvantageKit |

Compiled and tested against: WPILib 2026, AdvantageKit 26.0.2, PhotonLib v2026.3.2, PathPlannerLib 2026.1.2, Phoenix 6 26.1.3, REVLib 2026.0.5, PWF 2026.3.28.

---

## Controllers

One interface for Xbox and PS4 controllers, so bindings don't change when the driver switches controllers. Face buttons are named by position: up = Y/Triangle, down = A/Cross, left = X/Square, right = B/Circle. PS4 triggers are rescaled to 0–1 like Xbox triggers.

```java
Controller driver = new XboxController(0);          // or new PS4Controller(0)
Controller operator = new PS4Controller(1, 0.1);    // custom trigger deadband (default 0.2)

driver.rightBumper().whileTrue(intake.run());
driver.rightTriggerMin().whileTrue(shooter.spinUp());   // trigger pressed past the deadband
double forward = -driver.getLeftY();
driver.setRumble(RumbleType.kBothRumble, 0.5);
```

`getWpilibController()` returns the underlying WPILib controller for anything else.

## Logging

```java
// Once, in the Robot constructor (tunable numbers are fixed at their defaults unless this is on):
LoggedTunableNumber.setTuningMode(Constants.SystemConstants.kDebug);

LoggedTunableNumber kP = new LoggedTunableNumber("Arm/kP", 4.0);   // dashboard: /Tuning/Arm/kP
LoggedTunableNumber.ifChanged(hashCode(), values -> pid.setP(values[0]), kP);

LoggedTracer.reset();                  // start of robotPeriodic
CommandScheduler.getInstance().run();
LoggedTracer.record("Commands");       // logs Utilities/LoggedTracer/CommandsMS

new LoggedPrintCommand("Auto", "Starting two-piece");   // prints and logs, runs while disabled
```

## Vision

`Camera` wraps a PhotonVision camera. It handles multi-tag pose estimation with a single-tag fallback, rejects unreliable single-tag estimates, computes distance-based trust, and logs under `Utilities/Camera/<name>/...`.

```java
Camera front = new Camera("front-camera")
    .withPoseEstimation(robotToFrontCamera, FieldConstants.fieldLayout)
    .withMaxSingleTagAmbiguity(0.2)      // defaults shown
    .withMaxSingleTagDistance(4.0);

// periodic():
front.update();
front.generatePoseEstimates(swerve::addVisionMeasurement);
```

- **`VisionSim`** simulates the cameras in desktop simulation: `new VisionSim(layout).addCamera(front)`, then `update(truePose)` every loop. The default camera is 1280×720, 70° horizontal FOV, 30 FPS. Use `VisionSim.cameraProperties(...)` to customize it.
- **`PhotonHelper.importAprilTagField("10.2.17.11", Path.of(...))`** uploads a field layout JSON to a coprocessor. It returns true on success and reports errors to the Driver Station.
- **`AprilTagStruct.INSTANCE`** lets you log `AprilTag` objects: `Logger.recordOutput("Tags", AprilTagStruct.INSTANCE, tags)`.

## Math

```java
double pulse = TCMath.map(joystick, -1, 1, 500, 2500);
boolean atSpeed = TCMath.isWithinTolerance(rpm, target, 50);
boolean inZone = TCMath.isInBoundingBox(pose.getTranslation(), FieldConstants.blueAllianceZone);
Rotation2d yaw = TCMath.getYawToPose(robotPose, targetPose);

InterpolationTable rpmTable = new InterpolationTable(
    new File(Filesystem.getDeployDirectory(), "ShooterRPM.csv"));        // header row, x col 0, y col 1
double rpm = rpmTable.getValue(distance);

Pose3d hood = PoseUtil.compose(turretPose, PoseUtil.rotateAbout(hoodPivot, hoodRotation));
```

## Field

Define field locations once from the blue side, and `apply(...)` flips them when you're on red.

```java
// Optional (defaults: this season's WPILib field size, rotational symmetry like 2026):
AllianceFlipUtil.configure(FieldConstants.fieldLength, FieldConstants.fieldWidth,
    AllianceFlipUtil.Symmetry.ROTATIONAL);

Pose2d scoring = AllianceFlipUtil.apply(FieldConstants.blueScoringPose);
```

Use `Symmetry.MIRRORED` for seasons where the red side is a mirror image (only x flips). `flip(...)` always flips, regardless of alliance.

## Hardware

```java
HardwareHelper.configMotor(talonFx, talonConfig);     // retries up to 5 times
HardwareHelper.configMotor(sparkFlex, flexConfig);
HardwareHelper.configCANcoder(cancoder, cancoderConfig);
HardwareHelper.configServoHub(servoHub, servoHubConfig);
```

If every attempt fails, an error alert stays on the dashboard and the error is reported to the Driver Station.

```java
CandleLights leds = new CandleLights(31);
leds.configure(StripTypeValue.GRB, 1.0);
leds.colorFlow(8, 399, CandleLights.BLUE);   // also: solid, strobe, fire, rainbow, twinkle, clear

BatteryGauge.update(batteryFuelGauge);       // logs battery stats under Utilities/BatteryGauge
```

## Dashboard

Elastic dashboard notifications and tab switching (the official Elastic helper file):

```java
Elastic.sendNotification(new Elastic.Notification(Elastic.NotificationLevel.WARNING,
    "Vision", "Front camera disconnected"));
Elastic.selectTab("Teleop");
```

## Auto

PathPlanner setup for a swerve drivetrain. It configures AutoBuilder (mirrored on red), replayable pathfinding, and path logging.

```java
PathPlanner pathPlanner = new PathPlanner(
    swerve::getPose, swerve::resetOdometry, swerve::getRobotVelocity, swerve::setChassisSpeeds,
    PathPlannerConstants.kTranslationPID, PathPlannerConstants.kRotationPID, swerve);

Command auto = pathPlanner.Auto("Two Piece");
Command toAmp = pathPlanner.PathfindToPose(ampPose, new PathConstraints(3.0, 3.0, 2 * Math.PI, 4 * Math.PI));
pathPlanner.OverrideRotation(() -> aimController.calculate());   // aim while following a path
```
