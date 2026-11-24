package org.team217.chickenlib.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.estimation.TargetModel;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

/**
 * Wrapper for a PhotonVision camera that packages the common support code: fetching results,
 * multi-tag pose estimation with a single-tag fallback, rejecting unreliable single-tag estimates,
 * distance-based trust (standard deviations), and AdvantageKit logging under {@code
 * Utilities/Camera/<name>/...}.
 *
 * <p>Pose estimation is off by default; enable it with {@link #withPoseEstimation}. Call {@link
 * #update()} once per loop, then {@link #generatePoseEstimates} to feed the drivetrain's pose
 * estimator:
 *
 * <pre>{@code
 * Camera front = new Camera("front").withPoseEstimation(robotToFrontCamera, fieldLayout);
 * // periodic():
 * front.update();
 * front.generatePoseEstimates(swerve::addVisionMeasurement);
 * }</pre>
 *
 * <p>Requires PhotonLib and AdvantageKit.
 */
public class Camera {

  /** Default limit on single-tag pose ambiguity (higher = more likely a mirror-image solve). */
  public static final double DEFAULT_MAX_SINGLE_TAG_AMBIGUITY = 0.2;

  /** Default limit on distance to a single tag, in meters, before its estimate is rejected. */
  public static final double DEFAULT_MAX_SINGLE_TAG_DISTANCE_METERS = 4.0;

  /** The PhotonVision camera. */
  private final PhotonCamera camera;
  /** Camera nickname (from the PhotonVision UI). */
  private final String name;
  /** Pose estimator, present once pose estimation is enabled. */
  private Optional<PhotonPoseEstimator> photonEstimator = Optional.empty();
  /** Robot-to-camera transform, or null if pose estimation isn't enabled. */
  private Transform3d cameraTransform;
  /** AprilTag layout used for tag poses (loaded lazily if not given). */
  private AprilTagFieldLayout fieldLayout;
  /** Single-tag estimates with ambiguity above this are rejected. */
  private double maxSingleTagAmbiguity = DEFAULT_MAX_SINGLE_TAG_AMBIGUITY;
  /** Single-tag estimates from tags farther than this (meters) are rejected. */
  private double maxSingleTagDistanceMeters = DEFAULT_MAX_SINGLE_TAG_DISTANCE_METERS;
  /** Results fetched by the last {@link #update()}. */
  private List<PhotonPipelineResult> unreadResults = new ArrayList<>();
  /** Timestamp of the last processed estimate (to skip duplicates). */
  private double prevTimestamp = 0;
  /** Number of single-tag estimates rejected for ambiguity. */
  private int rejectedAmbiguousCount = 0;
  /** Number of single-tag estimates rejected for distance. */
  private int rejectedFarCount = 0;

  /**
   * Construct the Camera object from the name of the PhotonCamera.
   *
   * @param name The nickname of the camera (found in the PhotonVision UI).
   */
  public Camera(String name) {
    this.camera = new PhotonCamera(name);
    this.name = name;
  }

  /**
   * Enables pose estimation using this season's default field layout ({@link
   * AprilTagFields#kDefaultField}).
   *
   * @param cameraTransform robot-to-camera transform in the robot coordinate system
   * @return this, for chaining with the constructor
   */
  public Camera withPoseEstimation(Transform3d cameraTransform) {
    return withPoseEstimation(cameraTransform, AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField));
  }

  /**
   * Enables pose estimation.
   *
   * @param cameraTransform robot-to-camera transform (robot center ➔ camera) in the robot coordinate
   *     system
   * @param fieldLayout AprilTag layout of the field
   * @return this, for chaining with the constructor
   */
  public Camera withPoseEstimation(Transform3d cameraTransform, AprilTagFieldLayout fieldLayout) {
    PhotonPoseEstimator estimator = new PhotonPoseEstimator(fieldLayout, cameraTransform);
    estimator.setTagModel(TargetModel.kAprilTag36h11); // 36h11 is the current FRC AprilTag family
    this.photonEstimator = Optional.of(estimator);
    this.cameraTransform = cameraTransform;
    this.fieldLayout = fieldLayout;
    return this;
  }

  /**
   * Sets the single-tag ambiguity limit. Single-tag estimates whose ambiguity is above this are
   * rejected: with one tag the solver can't reliably tell two mirror-image poses apart, and they can
   * be meters apart. Default 0.2.
   *
   * @param maxAmbiguity largest accepted ambiguity (0-1)
   * @return this, for chaining
   */
  public Camera withMaxSingleTagAmbiguity(double maxAmbiguity) {
    this.maxSingleTagAmbiguity = maxAmbiguity;
    return this;
  }

  /**
   * Sets the single-tag distance limit. Single-tag estimates from a tag farther than this
   * (camera-measured) are rejected: a far tag is only a few pixels wide, so its pose solve is
   * unreliable. Default 4 m.
   *
   * @param meters largest accepted distance to a single tag
   * @return this, for chaining
   */
  public Camera withMaxSingleTagDistance(double meters) {
    this.maxSingleTagDistanceMeters = meters;
    return this;
  }

  /**
   * Returns the best target in the newest result, as chosen by the PhotonVision UI's sort setting.
   *
   * @return the best target, or empty if there are no results or no targets
   */
  public Optional<PhotonTrackedTarget> getBestTarget() {
    if (unreadResults.isEmpty()) {
      return Optional.empty();
    }
    PhotonPipelineResult latest = unreadResults.get(unreadResults.size() - 1);
    if (latest.getTargets().isEmpty()) {
      return Optional.empty();
    }
    return Optional.of(latest.getBestTarget());
  }

  /**
   * Estimates the robot pose from one result, preferring the coprocessor's multi-tag solution and
   * falling back on the lowest-ambiguity single tag. Single-tag estimates that are too ambiguous or
   * too far away are rejected (and counted in the log).
   *
   * @param result one pipeline result from {@link #getUnreadResults()}
   * @return the estimate, or empty if there are no targets or the estimate is unreliable
   */
  public Optional<EstimatedRobotPose> getPoseEstimate(PhotonPipelineResult result) {
    if (photonEstimator.isEmpty()) {
      return Optional.empty();
    }
    Optional<EstimatedRobotPose> visionEst = photonEstimator.get().estimateCoprocMultiTagPose(result);
    if (visionEst.isEmpty()) {
      visionEst = photonEstimator.get().estimateLowestAmbiguityPose(result);
      if (visionEst.isPresent()
          && visionEst.get().targetsUsed.stream()
              .anyMatch(t -> t.getPoseAmbiguity() > maxSingleTagAmbiguity)) {
        rejectedAmbiguousCount++;
        Logger.recordOutput(logKey("PoseEstimate/RejectedAmbiguous"), rejectedAmbiguousCount);
        return Optional.empty();
      }
      if (visionEst.isPresent()
          && visionEst.get().targetsUsed.stream()
              .anyMatch(
                  t -> t.getBestCameraToTarget().getTranslation().getNorm() > maxSingleTagDistanceMeters)) {
        rejectedFarCount++;
        Logger.recordOutput(logKey("PoseEstimate/RejectedFar"), rejectedFarCount);
        return Optional.empty();
      }
    }
    return visionEst;
  }

  /**
   * Average distance from the estimated robot pose to the tags used (PhotonVision example
   * heuristic).
   *
   * @param estimatedPose estimated robot pose
   * @param targets tags used for the estimate
   * @return average distance in meters, or 0 if none of the tags are in the layout
   */
  private double averageTagDistance(Pose2d estimatedPose, List<PhotonTrackedTarget> targets) {
    int numTags = 0;
    double total = 0;
    for (PhotonTrackedTarget target : targets) {
      Optional<Pose3d> tagPose = photonEstimator.get().getFieldTags().getTagPose(target.getFiducialId());
      if (tagPose.isEmpty()) {
        continue;
      }
      numTags++;
      total += tagPose.get().toPose2d().getTranslation().getDistance(estimatedPose.getTranslation());
    }
    return numTags == 0 ? 0.0 : total / numTags;
  }

  /**
   * Standard deviations for a vision measurement (smaller = more trusted), based on distance and
   * tag count. Heuristic from Byting Bulldogs 3539. A single tag beyond about 6.3 m is effectively
   * ignored.
   *
   * @param averageDistance average distance to the tags used (meters)
   * @param numTargets number of tags used
   * @return standard deviations for x (m), y (m) and heading (rad)
   */
  public static Matrix<N3, N1> visionStdDevs(double averageDistance, int numTargets) {
    double targetMultiplier = 1;
    double visionCutOffDistance = 4;
    double distanceFactor = 0.1466 * Math.pow(1.6903, averageDistance);
    if (numTargets == 1) {
      if (distanceFactor > visionCutOffDistance) {
        return VecBuilder.fill(99999, 99999, 99999);
      }
      targetMultiplier = 3;
    }
    return VecBuilder.fill(
        distanceFactor * targetMultiplier,
        distanceFactor * targetMultiplier,
        3 + 15 * distanceFactor * targetMultiplier);
  }

  /**
   * Processes every unread result and passes each valid pose estimate (with timestamp and standard
   * deviations) to the consumer.
   *
   * @param estConsumer receives each estimate, typically the drivetrain's addVisionMeasurement
   */
  public void generatePoseEstimates(EstimateConsumer estConsumer) {
    boolean noPose = true;
    for (PhotonPipelineResult unreadResult : unreadResults) {
      Optional<EstimatedRobotPose> estimatedPose = getPoseEstimate(unreadResult);
      if (estimatedPose.isPresent()) {
        noPose = false;
        processPoseEstimate(estimatedPose.get(), estConsumer);
      }
    }
    if (noPose) {
      logNoEstimate();
    }
  }

  /**
   * Fixes the estimate's timestamp, computes its trust, passes it on and logs it.
   *
   * @param estPose estimate from PhotonVision
   * @param estConsumer receives the estimate
   */
  private void processPoseEstimate(EstimatedRobotPose estPose, EstimateConsumer estConsumer) {
    // Timestamp can't be greater than current time.
    double timestamp = Math.min(estPose.timestampSeconds, Timer.getFPGATimestamp());
    // Skip a frame that was already processed.
    if (timestamp == prevTimestamp) {
      logNoEstimate();
      return;
    }
    prevTimestamp = timestamp;
    Pose2d estPose2d = estPose.estimatedPose.toPose2d();
    double distance = averageTagDistance(estPose2d, estPose.targetsUsed);
    Matrix<N3, N1> stdDevs = visionStdDevs(distance, estPose.targetsUsed.size());
    estConsumer.accept(estPose2d, timestamp, stdDevs);
    Logger.recordOutput(logKey("PoseEstimate/Pose"), estPose2d);
    Logger.recordOutput(logKey("PoseEstimate/TargetsUsed"), estPose.targetsUsed.size());
    Logger.recordOutput(logKey("PoseEstimate/Timestamp"), timestamp);
  }

  /** Logs an empty estimate, so the log shows when the camera had nothing. */
  private void logNoEstimate() {
    Logger.recordOutput(logKey("PoseEstimate/Pose"), Pose2d.kZero);
    Logger.recordOutput(logKey("PoseEstimate/TargetsUsed"), 0);
    Logger.recordOutput(logKey("PoseEstimate/Timestamp"), 0.0);
  }

  /**
   * Builds a log key for this camera.
   *
   * @param suffix part after the camera name
   * @return Utilities/Camera/(name)/(suffix)
   */
  private String logKey(String suffix) {
    return "Utilities/Camera/" + name + "/" + suffix;
  }

  /** Passes a pose estimate to the drivetrain (matches addVisionMeasurement's signature). */
  @FunctionalInterface
  public interface EstimateConsumer {
    /**
     * Receives one pose estimate.
     *
     * @param pose estimated robot pose
     * @param timestamp FPGA time the image was captured, in seconds
     * @param estimationStdDevs standard deviations for x, y and heading
     */
    void accept(Pose2d pose, double timestamp, Matrix<N3, N1> estimationStdDevs);
  }

  /**
   * Returns the camera's nickname.
   *
   * @return the name from the PhotonVision UI
   */
  public String getName() {
    return name;
  }

  /**
   * Returns the robot-to-camera transform.
   *
   * @return the transform, or null if pose estimation is not enabled
   */
  public Transform3d getTransform() {
    return cameraTransform;
  }

  /**
   * Misspelled original name of {@link #getTransform()}.
   *
   * @return the robot-to-camera transform, or null
   * @deprecated use {@link #getTransform()}. Kept so 2026 robot code compiles unchanged.
   */
  @Deprecated
  public Transform3d geTransform() {
    return getTransform();
  }

  /**
   * Returns the underlying PhotonCamera, e.g. to attach a simulated camera in simulation.
   *
   * @return the PhotonVision camera
   */
  public PhotonCamera getPhotonCamera() {
    return camera;
  }

  /**
   * Returns the results fetched by the last {@link #update()}.
   *
   * @return the results, oldest first
   */
  public List<PhotonPipelineResult> getUnreadResults() {
    return unreadResults;
  }

  /**
   * Returns the newest result fetched by the last {@link #update()}.
   *
   * @return the newest result, or empty if there were none
   */
  public Optional<PhotonPipelineResult> getLatestResult() {
    if (unreadResults.isEmpty()) {
      return Optional.empty();
    }
    return Optional.of(unreadResults.get(unreadResults.size() - 1));
  }

  /**
   * Looks up the field poses of the AprilTags in a list of targets.
   *
   * @param targets detected targets
   * @return field poses of the targets' tags (tags not in the layout are skipped)
   */
  public List<Pose3d> getSeenTagPoses(List<PhotonTrackedTarget> targets) {
    List<Pose3d> tagPoses = new ArrayList<>();
    AprilTagFieldLayout layout = layout();
    for (PhotonTrackedTarget target : targets) {
      layout.getTagPose(target.getFiducialId()).ifPresent(tagPoses::add);
    }
    return tagPoses;
  }

  /**
   * Returns the field poses of the AprilTags in the newest frame.
   *
   * @return tag poses (empty if there's no frame)
   */
  public List<Pose3d> getLatestSeenTagPoses() {
    return getLatestResult().map(r -> getSeenTagPoses(r.targets)).orElseGet(ArrayList::new);
  }

  /**
   * Swaps the AprilTag layout (e.g. when a dashboard layout chooser changes).
   *
   * @param layout the new layout
   */
  public void updateFieldLayout(AprilTagFieldLayout layout) {
    this.fieldLayout = layout;
    if (photonEstimator.isEmpty()) {
      DriverStation.reportWarning("Camera " + name + " does not support PoseEstimation.", false);
      return;
    }
    photonEstimator.get().setFieldTags(layout);
  }

  /**
   * Returns the field layout, loading the season default the first time if none was given.
   *
   * @return the AprilTag layout
   */
  private AprilTagFieldLayout layout() {
    if (fieldLayout == null) {
      fieldLayout = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
    }
    return fieldLayout;
  }

  /**
   * Fetches the latest results from the camera. Call once per loop. Also logs the field poses of
   * the tags in the newest frame, for AdvantageScope's 3D view.
   */
  public void update() {
    unreadResults = camera.getAllUnreadResults();
    if (!unreadResults.isEmpty()) {
      Logger.recordOutput(logKey("TagPoses"), getLatestSeenTagPoses().toArray(new Pose3d[0]));
    }
  }
}
