package org.team217.chickenlib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.sun.net.httpserver.HttpServer;
import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import java.net.InetSocketAddress;
import java.net.URI;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** Tests for the vision module parts that don't need a camera. */
class VisionTest {

  /** Regression test: AprilTagStruct has a type name and round-trips IDs above 127. */
  @Test
  void aprilTagStructRoundTrip() {
    AprilTagStruct struct = AprilTagStruct.INSTANCE;
    assertEquals("AprilTag", struct.getTypeName()); // the old version threw here
    assertEquals("struct:AprilTag", struct.getTypeString());
    for (int id : new int[] {1, 22, 200}) { // 200 > 127 checks unsigned handling
      AprilTag tag = new AprilTag(id, new Pose3d(new Translation3d(1.5, 2.5, 0.3), new Rotation3d(0, 0, 1.2)));
      ByteBuffer bb = ByteBuffer.allocate(struct.getSize()).order(ByteOrder.LITTLE_ENDIAN);
      struct.pack(bb, tag);
      bb.flip();
      AprilTag back = struct.unpack(bb);
      assertEquals(id, back.ID);
      assertEquals(0, back.pose.getTranslation().getDistance(tag.pose.getTranslation()), 1e-12);
    }
  }

  /** Vision trust drops with distance, multi-tag is trusted more, and far single tags are ignored. */
  @Test
  void stdDevsGrowWithDistanceAndTrustMultiTagMore() {
    double near = Camera.visionStdDevs(1.0, 2).get(0, 0);
    double far = Camera.visionStdDevs(3.0, 2).get(0, 0);
    double single = Camera.visionStdDevs(1.0, 1).get(0, 0);
    assertTrue(far > near, "farther tags should be trusted less");
    assertTrue(single > near, "a single tag should be trusted less than several");
    // The single-tag cutoff is where 0.1466 * 1.6903^d exceeds 4, i.e. about 6.3 m
    assertTrue(Camera.visionStdDevs(6.0, 1).get(0, 0) < 99999, "6 m single tag is still used");
    assertEquals(99999, Camera.visionStdDevs(6.5, 1).get(0, 0), 1e-9, "very far single tag is ignored");
    assertTrue(Camera.visionStdDevs(6.5, 2).get(0, 0) < 99999, "the cutoff only applies to single tags");
  }

  /** Horizontal-to-diagonal field of view conversion is correct. */
  @Test
  void diagonalFovFromHorizontal() {
    // Square image: diagonal FOV is wider than horizontal
    double diag = Math.toDegrees(VisionSim.diagonalFovRadians(1280, 720, 70));
    assertTrue(diag > 70 && diag < 90, "diag " + diag);
    // Degenerate check: zero height makes diagonal == horizontal
    assertEquals(70, Math.toDegrees(VisionSim.diagonalFovRadians(1280, 0, 70)), 1e-9);
  }

  /**
   * The layout upload sends a correct multipart form to PhotonVision's API (checked against a local
   * test server).
   *
   * @param dir temporary folder for the test layout file
   * @throws Exception if the file or test server fails
   */
  @Test
  void uploadsFieldLayoutAsMultipartForm(@TempDir Path dir) throws Exception {
    Path layout = dir.resolve("custom-field.json");
    Files.writeString(layout, "{\"tags\":[],\"field\":{\"length\":16.5,\"width\":8.0}}");

    AtomicReference<String> path = new AtomicReference<>();
    AtomicReference<String> contentType = new AtomicReference<>();
    AtomicReference<String> body = new AtomicReference<>();
    HttpServer server = HttpServer.create(new InetSocketAddress("127.0.0.1", 0), 0);
    server.createContext(
        "/",
        exchange -> {
          path.set(exchange.getRequestURI().getPath());
          contentType.set(exchange.getRequestHeaders().getFirst("Content-Type"));
          body.set(new String(exchange.getRequestBody().readAllBytes(), StandardCharsets.UTF_8));
          exchange.sendResponseHeaders(200, -1);
          exchange.close();
        });
    server.start();
    try {
      int status =
          PhotonHelper.uploadAprilTagFieldLayout(
              URI.create("http://127.0.0.1:" + server.getAddress().getPort()), layout);
      assertEquals(200, status);
      assertEquals("/api/settings/aprilTagFieldLayout", path.get());
      assertTrue(contentType.get().startsWith("multipart/form-data; boundary="));
      String boundary = contentType.get().substring(contentType.get().indexOf('=') + 1);
      assertTrue(body.get().startsWith("--" + boundary + "\r\n"));
      assertTrue(body.get().contains("name=\"data\"; filename=\"custom-field.json\""));
      assertTrue(body.get().contains("\"length\":16.5"));
      assertTrue(body.get().endsWith("\r\n--" + boundary + "--\r\n"));
    } finally {
      server.stop(0);
    }
  }
}
