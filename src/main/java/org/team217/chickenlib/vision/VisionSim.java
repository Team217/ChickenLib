package org.team217.chickenlib.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;

/**
 * Simulates PhotonVision cameras. Each frame, PhotonVision's {@link VisionSystemSim} works out
 * which AprilTags each camera would see from the robot's true (physics) pose and publishes results
 * on the same NetworkTables topics a real coprocessor would, so the normal {@link Camera} code reads
 * them unchanged, including multi-tag pose estimation.
 *
 * <pre>{@code
 * VisionSim sim = new VisionSim(fieldLayout);
 * sim.addCamera(frontCamera);
 * // simulationPeriodic():
 * sim.update(driveSim.getTrueRobotPose());
 * }</pre>
 *
 * <p>Requires PhotonLib.
 */
public class VisionSim {
  /** Default simulated image width in pixels (matches the 2026 robot's cameras). */
  public static final int DEFAULT_WIDTH = 1280;

  /** Default simulated image height in pixels. */
  public static final int DEFAULT_HEIGHT = 720;

  /** Default horizontal field of view in degrees. */
  public static final double DEFAULT_HORIZONTAL_FOV_DEG = 70.0;

  /** Default frame rate. */
  public static final double DEFAULT_FPS = 30.0;

  /** PhotonVision's simulated vision system. */
  private final VisionSystemSim visionSim = new VisionSystemSim("main");
  /** Current AprilTag layout. */
  private AprilTagFieldLayout layout;

  /**
   * Creates a vision simulation for a field.
   *
   * @param layout AprilTag layout of the field
   */
  public VisionSim(AprilTagFieldLayout layout) {
    this.layout = layout;
    visionSim.addAprilTags(layout);
  }

  /**
   * Simulates a camera with the default properties. The camera must have pose estimation enabled.
   *
   * @param camera camera to simulate
   */
  public void addCamera(Camera camera) {
    addCamera(camera, cameraProperties(DEFAULT_WIDTH, DEFAULT_HEIGHT, DEFAULT_HORIZONTAL_FOV_DEG, DEFAULT_FPS));
  }

  /**
   * Simulates a camera with custom properties. The camera must have pose estimation enabled (its
   * mount transform is needed); cameras without it are skipped.
   *
   * @param camera camera to simulate
   * @param properties simulated resolution, field of view, noise and latency
   */
  public void addCamera(Camera camera, SimCameraProperties properties) {
    if (camera.getTransform() == null) {
      return;
    }
    PhotonCameraSim cameraSim = new PhotonCameraSim(camera.getPhotonCamera(), properties, layout);
    // Streams render images on the CPU; leave them off unless debugging what a camera sees.
    cameraSim.enableRawStream(false);
    cameraSim.enableProcessedStream(false);
    cameraSim.enableDrawWireframe(false);
    visionSim.addCamera(cameraSim, camera.getTransform());
  }

  /**
   * Swaps the AprilTag layout (e.g. when the dashboard layout chooser changes).
   *
   * @param layout the new layout
   */
  public void updateFieldLayout(AprilTagFieldLayout layout) {
    this.layout = layout;
    visionSim.clearAprilTags();
    visionSim.addAprilTags(layout);
  }

  /**
   * Renders one frame for every camera from the robot's true pose.
   *
   * @param groundTruthPose the robot's true pose from the physics simulation
   */
  public void update(Pose2d groundTruthPose) {
    visionSim.update(groundTruthPose);
  }

  /**
   * Returns the underlying PhotonVision simulation (e.g. for its debug Field2d).
   *
   * @return the vision system simulation
   */
  public VisionSystemSim getVisionSystemSim() {
    return visionSim;
  }

  /**
   * Builds simulated camera properties from a horizontal field of view, with realistic calibration
   * error and latency.
   *
   * @param width image width in pixels
   * @param height image height in pixels
   * @param horizontalFovDeg horizontal field of view in degrees
   * @param fps frame rate
   * @return the camera properties
   */
  public static SimCameraProperties cameraProperties(int width, int height, double horizontalFovDeg, double fps) {
    SimCameraProperties props = new SimCameraProperties();
    props.setCalibration(width, height, Rotation2d.fromRadians(diagonalFovRadians(width, height, horizontalFovDeg)));
    props.setCalibError(0.35, 0.10);
    props.setFPS(fps);
    props.setAvgLatencyMs(35);
    props.setLatencyStdDevMs(5);
    return props;
  }

  /**
   * Converts a horizontal field of view to a diagonal one (PhotonVision's calibration takes the
   * diagonal).
   *
   * @param width image width in pixels
   * @param height image height in pixels
   * @param horizontalFovDeg horizontal field of view in degrees
   * @return diagonal field of view in radians
   */
  public static double diagonalFovRadians(double width, double height, double horizontalFovDeg) {
    double halfHorizontal = Math.toRadians(horizontalFovDeg) / 2.0;
    return 2.0 * Math.atan(Math.tan(halfHorizontal) * Math.hypot(width, height) / width);
  }
}
