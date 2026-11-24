# Moving the 2026 robot code onto ChickenLib

How to switch `2026-robot-code` (or any project with the old `frc.robot.utilities` folder) to ChickenLib. Nothing here has been applied to the robot code yet.

## 1. Install the vendordep

Install ChickenLib (see the [README](../README.md#installing-in-a-robot-project)). The 2026 robot already has every vendordep the modules need.

## 2. Change imports

| Old import | New import |
|---|---|
| `frc.robot.utilities.controller.*` | `org.team217.chickenlib.controller.*` |
| `frc.robot.utilities.logging.*` | `org.team217.chickenlib.logging.*` |
| `frc.robot.utilities.vision.Camera` / `VisionSim` / `PhotonHelper` / `AprilTagStruct` | `org.team217.chickenlib.vision.*` |
| `frc.robot.utilities.pathplanner.*` | `org.team217.chickenlib.auto.*` |
| `frc.robot.utilities.TCMath` / `InterpolationTable` | `org.team217.chickenlib.math.*` |
| `frc.robot.utilities.AllianceFlipUtil` | `org.team217.chickenlib.field.AllianceFlipUtil` |
| `frc.robot.utilities.HardwareHelper` / `BatteryGauge` | `org.team217.chickenlib.hardware.*` |
| `frc.robot.utilities.Elastic` | `org.team217.chickenlib.dashboard.Elastic` |

Then delete the moved files from `frc/robot/utilities/`.

## 3. Code changes

Most classes are drop-in. These need small edits:

| Where | Old | New |
|---|---|---|
| `Robot` constructor | (tuning followed `SystemConstants.kDebug` automatically) | Add `LoggedTunableNumber.setTuningMode(SystemConstants.kDebug);` before creating subsystems |
| Robot containers | `new PathPlanner(swerveSubsystem)` | `new PathPlanner(swerveSubsystem::getPose, swerveSubsystem::resetOdometry, swerveSubsystem::getRobotVelocity, swerveSubsystem::setChassisSpeeds, PathPlannerConstants.kTranslationPID, PathPlannerConstants.kRotationPID, swerveSubsystem)` |
| `Camera` setup | `.withPoseEstimation(transform)` (used `FieldConstants.fieldLayout`) | `.withPoseEstimation(transform, FieldConstants.fieldLayout)`. The one-argument version uses WPILib's default 2026 layout. |
| Camera thresholds | `VisionConstants.kMaxSingleTagAmbiguity` / `kMaxSingleTagDistanceMeters` | Same defaults (0.2, 4.0) built in. To change them: `.withMaxSingleTagAmbiguity(...)` / `.withMaxSingleTagDistance(...)` |
| `camera.unreadResults` field | public field | `camera.getUnreadResults()` |
| `camera.geTransform()` | | `camera.getTransform()` (the old name still works, marked deprecated) |
| `PhotonHelper.importAprilTagField(ip, layoutType)` | took the layout enum | `PhotonHelper.importAprilTagField(ip, layoutType.getPath())` |
| `VisionSim` | read `SimConstants` camera settings | Same values are the defaults. To change: `addCamera(camera, VisionSim.cameraProperties(w, h, fovDeg, fps))` |
| Controllers | deadband from `OperatorConstants.kDeadband` | Default 0.2 (same). To change: `new XboxController(port, deadband)` |
| `AllianceFlipUtil` | used `FieldConstants.fieldLength/fieldWidth` | Optional: `AllianceFlipUtil.configure(FieldConstants.fieldLength, FieldConstants.fieldWidth, Symmetry.ROTATIONAL)` at startup. Without it, it uses WPILib's 2026 field size. |
| `Candle` (static class) | `Candle.candleSetup()`, `Candle.enabledCANdle()`, ... | Keep it in robot code, but build it on `CandleLights`: `leds.configure(StripTypeValue.GRB, 1)`, `leds.colorFlow(start, end, CandleLights.BLUE)`, ... |

## 4. Bugs fixed in the move

Behavior changes worth knowing about:

1. **`TCMath.isInBoundingBox` was wrong.** It used `Rectangle2d.intersects`, which only checks the rectangle's *edge*, so a robot inside a zone returned false. It now uses `contains` (inside or on the edge). The 2026 code doesn't call it yet, so no match behavior changes.
2. **`AprilTagStruct.getTypeName()` threw an exception.** WPILib 2026 calls that method when publishing or logging a struct, so using the struct would have crashed. It now returns `"AprilTag"`. Tag IDs above 127 also decode correctly now.
3. **`HardwareHelper` failure alerts disappeared immediately.** The alert was closed on the line after it was created. Alerts now stay on the dashboard, and the message includes the error code.
4. **`LoggedTunableNumber.ifChanged` ran its action twice.** With several numbers, it stopped checking after the first one that changed, so the others reported a change again on the next loop. It now checks all of them.
5. **`InterpolationTable`** no longer prints every CSV line to the console, skips blank lines, and rejects arrays of different lengths.
6. **`PhotonHelper`** uses Java's built-in HTTP client (the robot project's OkHttp dependency is no longer needed for it), reports non-success responses, and closes the connection properly.
7. **`Camera`** no longer divides by zero when none of the seen tags are in the field layout.

## 5. What stays in robot code

These are specific to the 2026 game or to this robot, so they weren't moved:

| File | Why it stays |
|---|---|
| `FMSData` | 2026 hub shift schedule |
| `FuelSim`, `TrenchFuelCollisions` | 2026 FUEL and field simulation |
| `ShootWhileStatic` | Uses this robot's Swerve, Flywheel and Hood (its math is now `TCMath.getYawToPose` / `getDistanceToPose`) |
| `RobotVisualizer` | This robot's 3D model (its pose helpers are now `PoseUtil.rotateAbout` / `compose`) |
| `Candle` | This robot's LED layout and hood indicators (build it on `CandleLights`) |
