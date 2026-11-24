package org.team217.chickenlib.auto;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.FileVersionException;
import com.pathplanner.lib.util.PathPlannerLogging;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.PrintCommand;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.IOException;
import java.util.HashMap;
import java.util.Map;
import java.util.function.BiConsumer;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.json.simple.parser.ParseException;
import org.littletonrobotics.junction.Logger;

/**
 * One-stop PathPlanner setup for a holonomic (swerve) drivetrain: configures AutoBuilder
 * (mirrored for the red alliance), AdvantageKit-replayable pathfinding, path logging under {@code
 * Utilities/PathPlanner/...}, and helpers for autos, paths, pathfinding and feedback overrides.
 *
 * <pre>{@code
 * PathPlanner pathPlanner = new PathPlanner(
 *     swerve::getPose, swerve::resetOdometry, swerve::getRobotVelocity, swerve::setChassisSpeeds,
 *     new PIDConstants(5.0, 0.0, 0.0), new PIDConstants(5.0, 0.0, 0.0), swerve);
 * Command auto = pathPlanner.Auto("Two Piece");
 * }</pre>
 *
 * <p>The robot configuration comes from the PathPlanner GUI settings in the deploy directory.
 * Requires PathPlannerLib and AdvantageKit.
 */
public class PathPlanner {
  /** Constraints used by {@link #PathfindToPose(Pose2d)} when none are given (slow, safe). */
  public static final PathConstraints DEFAULT_PATHFIND_CONSTRAINTS =
      new PathConstraints(1.0, 1.0, 2 * Math.PI, 4 * Math.PI);

  /** Paths loaded ahead of time by {@link #preloadPath}, by name. */
  private final Map<String, PathPlannerPath> preloadedPaths = new HashMap<>();

  /**
   * Configures PathPlanner, ignoring PathPlanner's module feedforwards.
   *
   * @param poseSupplier robot pose
   * @param resetPose resets odometry to a pose (used at the start of autos)
   * @param robotRelativeSpeeds current ROBOT-RELATIVE chassis speeds
   * @param driveRobotRelative drives at ROBOT-RELATIVE chassis speeds
   * @param translationPID translation feedback gains
   * @param rotationPID rotation feedback gains
   * @param driveSubsystem the drivetrain subsystem (command requirement)
   */
  public PathPlanner(
      Supplier<Pose2d> poseSupplier,
      Consumer<Pose2d> resetPose,
      Supplier<ChassisSpeeds> robotRelativeSpeeds,
      Consumer<ChassisSpeeds> driveRobotRelative,
      PIDConstants translationPID,
      PIDConstants rotationPID,
      Subsystem driveSubsystem) {
    this(
        poseSupplier,
        resetPose,
        robotRelativeSpeeds,
        (speeds, feedforwards) -> driveRobotRelative.accept(speeds),
        translationPID,
        rotationPID,
        driveSubsystem);
  }

  /**
   * Configures PathPlanner, passing PathPlanner's module feedforwards to the drivetrain.
   *
   * @param poseSupplier robot pose
   * @param resetPose resets odometry to a pose (used at the start of autos)
   * @param robotRelativeSpeeds current ROBOT-RELATIVE chassis speeds
   * @param driveRobotRelative drives at ROBOT-RELATIVE chassis speeds with module feedforwards
   * @param translationPID translation feedback gains
   * @param rotationPID rotation feedback gains
   * @param driveSubsystem the drivetrain subsystem (command requirement)
   */
  public PathPlanner(
      Supplier<Pose2d> poseSupplier,
      Consumer<Pose2d> resetPose,
      Supplier<ChassisSpeeds> robotRelativeSpeeds,
      BiConsumer<ChassisSpeeds, DriveFeedforwards> driveRobotRelative,
      PIDConstants translationPID,
      PIDConstants rotationPID,
      Subsystem driveSubsystem) {
    PPHolonomicDriveController controller = new PPHolonomicDriveController(translationPID, rotationPID);
    try {
      AutoBuilder.configure(
          poseSupplier,
          resetPose,
          robotRelativeSpeeds,
          driveRobotRelative,
          controller,
          RobotConfig.fromGUISettings(),
          mirrorPath(),
          driveSubsystem);
    } catch (IOException | ParseException e) {
      DriverStation.reportError("PathPlanner: could not load the robot config from the GUI settings: " + e.getMessage(), e.getStackTrace());
    }

    Logger.recordOutput("Utilities/PathPlanner/CurrentPose", new Pose2d());
    Logger.recordOutput("Utilities/PathPlanner/TargetPose", new Pose2d());
    Logger.recordOutput("Utilities/PathPlanner/ActivePath", new Pose2d[] {new Pose2d()});
    PathPlannerLogging.setLogCurrentPoseCallback(pose -> Logger.recordOutput("Utilities/PathPlanner/CurrentPose", pose));
    PathPlannerLogging.setLogTargetPoseCallback(pose -> Logger.recordOutput("Utilities/PathPlanner/TargetPose", pose));
    PathPlannerLogging.setLogActivePathCallback(
        activePath ->
            Logger.recordOutput("Utilities/PathPlanner/ActivePath", activePath.toArray(new Pose2d[0])));

    Pathfinding.setPathfinder(new LocalADStarAK());
    CommandScheduler.getInstance().schedule(PathfindingCommand.warmupCommand());
  }

  /**
   * Decides when paths are mirrored.
   *
   * @return a supplier that is true when the Driver Station reports the red alliance
   */
  public BooleanSupplier mirrorPath() {
    return () -> {
      var alliance = DriverStation.getAlliance();
      return alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red;
    };
  }

  /**
   * Creates a command that runs a PathPlanner auto by name (and logs the selection).
   *
   * @param autoName name of the auto in the PathPlanner GUI
   * @return the auto command
   */
  public Command Auto(String autoName) {
    Logger.recordOutput("AutonSelected", autoName);
    return new PathPlannerAuto(autoName);
  }

  /**
   * Loads a path file ahead of time so {@link #Path(String)} doesn't read files during a match.
   *
   * @param pathName name of the path in the PathPlanner GUI
   */
  public void preloadPath(String pathName) {
    try {
      preloadedPaths.put(pathName, PathPlannerPath.fromPathFile(pathName));
    } catch (FileVersionException | IOException | ParseException e) {
      DriverStation.reportError(e.getMessage(), false);
    }
  }

  /**
   * Creates a command that follows a path by name (preloaded if available).
   *
   * @param pathName name of the path in the PathPlanner GUI
   * @return the path-following command, or a command that prints the error if the path can't load
   */
  public Command Path(String pathName) {
    PathPlannerPath path = preloadedPaths.get(pathName);
    if (path == null) {
      try {
        path = PathPlannerPath.fromPathFile(pathName);
      } catch (FileVersionException | IOException | ParseException e) {
        return new PrintCommand(e.getMessage());
      }
    }
    return AutoBuilder.followPath(path);
  }

  /**
   * Creates a command that pathfinds to a pose with the default (slow) constraints, ending
   * stopped.
   *
   * @param targetPose where to drive (blue-origin field coordinates)
   * @return the pathfinding command
   */
  public Command PathfindToPose(Pose2d targetPose) {
    return PathfindToPose(targetPose, DEFAULT_PATHFIND_CONSTRAINTS);
  }

  /**
   * Creates a command that pathfinds to a pose, ending stopped.
   *
   * @param targetPose where to drive (blue-origin field coordinates)
   * @param constraints velocity and acceleration limits
   * @return the pathfinding command
   */
  public Command PathfindToPose(Pose2d targetPose, PathConstraints constraints) {
    return AutoBuilder.pathfindToPose(targetPose, constraints, 0.0);
  }

  /**
   * Builds every auto in the deploy directory to catch errors (missing paths, bad named commands)
   * before a match.
   *
   * @return true if every auto built without errors
   */
  public boolean runAllAutonRoutines() {
    boolean errorFree = true;
    for (String autonName : AutoBuilder.getAllAutoNames()) {
      try {
        System.out.println("Running " + autonName + " auton...");
        Command auton = Auto(autonName);
        CommandScheduler.getInstance().schedule(auton.ignoringDisable(true));
        auton.cancel();
      } catch (Exception exception) {
        System.err.println(autonName + " auton failed to execute with the following error: \n\t" + exception);
        errorFree = false;
      }
    }
    return errorFree;
  }

  /**
   * Overrides PathPlanner's X feedback (e.g. with vision alignment).
   *
   * @param xValue replacement X feedback, in m/s
   */
  public void OverrideX(DoubleSupplier xValue) {
    PPHolonomicDriveController.overrideXFeedback(xValue);
  }

  /**
   * Overrides PathPlanner's Y feedback.
   *
   * @param yValue replacement Y feedback, in m/s
   */
  public void OverrideY(DoubleSupplier yValue) {
    PPHolonomicDriveController.overrideYFeedback(yValue);
  }

  /** Returns X feedback to PathPlanner's own controller. */
  public void ClearX() {
    PPHolonomicDriveController.clearXFeedbackOverride();
  }

  /** Returns Y feedback to PathPlanner's own controller. */
  public void ClearY() {
    PPHolonomicDriveController.clearYFeedbackOverride();
  }

  /**
   * Overrides PathPlanner's rotation feedback (e.g. to aim at a target while following a path).
   *
   * @param rotValue replacement rotation feedback, in rad/s
   */
  public void OverrideRotation(DoubleSupplier rotValue) {
    PPHolonomicDriveController.overrideRotationFeedback(rotValue);
  }

  /** Returns rotation feedback to PathPlanner's own controller. */
  public void ClearRotation() {
    PPHolonomicDriveController.clearRotationFeedbackOverride();
  }
}
