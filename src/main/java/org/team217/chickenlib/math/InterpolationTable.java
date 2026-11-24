package org.team217.chickenlib.math;

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.DriverStation;
import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/**
 * Lookup table with linear interpolation between points (e.g. distance → shooter RPM), built from
 * arrays or from a CSV file in the deploy directory:
 *
 * <pre>{@code
 * InterpolationTable rpm = new InterpolationTable(
 *     new File(Filesystem.getDeployDirectory(), "ShooterRPM.csv"));
 * double target = rpm.getValue(distanceMeters);
 * }</pre>
 *
 * Outside the table's range, the nearest end value is returned.
 */
public class InterpolationTable {
  /** The underlying WPILib interpolating map. */
  private final InterpolatingDoubleTreeMap table = new InterpolatingDoubleTreeMap();

  /**
   * Creates a table from x and y values.
   *
   * @param xValues x-values
   * @param yValues y-values (same length as xValues)
   */
  public InterpolationTable(double[] xValues, double[] yValues) {
    if (xValues.length != yValues.length) {
      throw new IllegalArgumentException(
          "xValues and yValues must have the same length (" + xValues.length + " vs " + yValues.length + ")");
    }
    for (int i = 0; i < xValues.length; i++) {
      table.put(xValues[i], yValues[i]);
    }
  }

  /**
   * Creates a table from two columns of a CSV file.
   *
   * @param csvFile file containing the values
   * @param xValuesIndex column (0-based) of the x-values
   * @param yValuesIndex column (0-based) of the y-values
   * @param fileIncludesHeader true if the first line is a header row to skip
   */
  public InterpolationTable(File csvFile, int xValuesIndex, int yValuesIndex, boolean fileIncludesHeader) {
    List<double[]> rows = readCsv(csvFile, xValuesIndex, yValuesIndex, fileIncludesHeader);
    for (double[] row : rows) {
      table.put(row[0], row[1]);
    }
  }

  /**
   * Creates a table from a CSV file with a header row, x in column 0 and y in column 1.
   *
   * @param csvFile file containing the values
   */
  public InterpolationTable(File csvFile) {
    this(csvFile, 0, 1, true);
  }

  /**
   * Reads (x, y) pairs from a CSV file. Blank lines are skipped. If the file can't be read, an
   * error is reported to the Driver Station and the rows read so far are returned.
   *
   * @param csvFile file to read
   * @param xValuesIndex column (0-based) of the x-values
   * @param yValuesIndex column (0-based) of the y-values
   * @param fileIncludesHeader true if the first line is a header row to skip
   * @return the (x, y) pairs, in file order
   */
  public static List<double[]> readCsv(File csvFile, int xValuesIndex, int yValuesIndex, boolean fileIncludesHeader) {
    List<double[]> rows = new ArrayList<>();
    try (BufferedReader br = new BufferedReader(new FileReader(csvFile))) {
      String line;
      boolean skipHeader = fileIncludesHeader;
      while ((line = br.readLine()) != null) {
        if (skipHeader) {
          skipHeader = false;
          continue;
        }
        if (line.isBlank()) {
          continue;
        }
        String[] values = line.split(",");
        rows.add(
            new double[] {
              Double.parseDouble(values[xValuesIndex].trim()), Double.parseDouble(values[yValuesIndex].trim())
            });
      }
    } catch (IOException e) {
      DriverStation.reportError("Failed to load " + csvFile.getName(), false);
    }
    return rows;
  }

  /**
   * Returns the underlying WPILib table.
   *
   * @return the interpolating map (changes to it affect this table)
   */
  public InterpolatingDoubleTreeMap getTable() {
    return table;
  }

  /**
   * Returns the interpolated y-value for an x-value.
   *
   * @param key the x-value
   * @return the y-value (interpolated between the nearest points)
   */
  public double getValue(double key) {
    return table.get(key);
  }
}
