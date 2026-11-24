package org.team217.chickenlib.vision;

import edu.wpi.first.wpilibj.DriverStation;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.net.URI;
import java.net.http.HttpClient;
import java.net.http.HttpRequest;
import java.net.http.HttpResponse;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Duration;
import java.util.UUID;

/**
 * Talks to a PhotonVision coprocessor's REST API.
 *
 * <p>Uses Java's built-in HTTP client, so no extra library (such as OkHttp) is needed.
 */
public final class PhotonHelper {
  /** Static utility class; not instantiable. */
  private PhotonHelper() {}

  /** PhotonVision's web/API port. */
  public static final int PHOTON_PORT = 5800;

  /** Shared HTTP client with a short connect timeout. */
  private static final HttpClient CLIENT =
      HttpClient.newBuilder().connectTimeout(Duration.ofSeconds(2)).build();

  /**
   * Uploads an AprilTag field layout JSON to a PhotonVision coprocessor, replacing the layout it
   * uses for pose estimation. Errors are reported to the Driver Station instead of thrown.
   *
   * @param host coprocessor IP address or hostname (e.g. "10.2.17.11" or "photonvision.local")
   * @param layoutJson path to the layout .json file (e.g. in the deploy directory)
   * @return true if PhotonVision accepted the upload
   */
  public static boolean importAprilTagField(String host, Path layoutJson) {
    try {
      int status = uploadAprilTagFieldLayout(URI.create("http://" + host + ":" + PHOTON_PORT), layoutJson);
      if (status / 100 != 2) {
        DriverStation.reportError("PhotonHelper: PhotonVision rejected the field layout (HTTP " + status + ")", false);
        return false;
      }
      return true;
    } catch (IOException | IllegalArgumentException e) {
      DriverStation.reportError("PhotonHelper: could not upload field layout: " + e.getMessage(), false);
      return false;
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
      return false;
    }
  }

  /**
   * Uploads an AprilTag field layout (multipart form field "data") and returns the HTTP status.
   *
   * @param baseUri PhotonVision base address, e.g. http://10.2.17.11:5800
   * @param layoutJson layout file to upload
   * @return the HTTP status code (2xx = accepted)
   * @throws IOException if the file can't be read or the coprocessor can't be reached
   * @throws InterruptedException if the thread is interrupted while waiting for the response
   */
  public static int uploadAprilTagFieldLayout(URI baseUri, Path layoutJson)
      throws IOException, InterruptedException {
    String boundary = "----ChickenLib" + UUID.randomUUID().toString().replace("-", "");
    byte[] body = multipartFile(boundary, "data", layoutJson.getFileName().toString(), Files.readAllBytes(layoutJson));
    HttpRequest request =
        HttpRequest.newBuilder(baseUri.resolve("/api/settings/aprilTagFieldLayout"))
            .timeout(Duration.ofSeconds(5))
            .header("Content-Type", "multipart/form-data; boundary=" + boundary)
            .POST(HttpRequest.BodyPublishers.ofByteArray(body))
            .build();
    return CLIENT.send(request, HttpResponse.BodyHandlers.discarding()).statusCode();
  }

  /**
   * Builds a multipart/form-data body containing one file.
   *
   * @param boundary part boundary (must match the Content-Type header)
   * @param fieldName form field name
   * @param fileName file name sent to the server
   * @param content file contents
   * @return the request body
   */
  static byte[] multipartFile(String boundary, String fieldName, String fileName, byte[] content) {
    ByteArrayOutputStream out = new ByteArrayOutputStream();
    String header =
        "--" + boundary + "\r\n"
            + "Content-Disposition: form-data; name=\"" + fieldName + "\"; filename=\"" + fileName + "\"\r\n"
            + "Content-Type: application/octet-stream\r\n\r\n";
    out.writeBytes(header.getBytes(StandardCharsets.UTF_8));
    out.writeBytes(content);
    out.writeBytes(("\r\n--" + boundary + "--\r\n").getBytes(StandardCharsets.UTF_8));
    return out.toByteArray();
  }
}
