package org.team217.chickenlib.mpc;

/**
 * Small dense linear-algebra helpers used by the MPC library.
 *
 * <p>Everything is plain {@code double[]} / {@code double[][]} (row-major) so the core library has
 * no dependencies and runs anywhere (roboRIO, Systemcore, desktop simulation, unit tests). The
 * matrices involved in FRC-sized MPC problems are small (tens to low hundreds of rows), so simple
 * loops are fast enough.
 */
public final class DenseMath {
  /** Static utility class; not instantiable. */
  private DenseMath() {}

  /**
   * Creates a matrix of zeros.
   *
   * @param rows number of rows
   * @param cols number of columns
   * @return a rows by cols matrix of zeros
   */
  public static double[][] zeros(int rows, int cols) {
    return new double[rows][cols];
  }

  /**
   * Creates an identity matrix.
   *
   * @param n size
   * @return the n by n identity matrix
   */
  public static double[][] identity(int n) {
    double[][] m = new double[n][n];
    for (int i = 0; i < n; i++) {
      m[i][i] = 1.0;
    }
    return m;
  }

  /**
   * Deep-copies a matrix.
   *
   * @param a matrix to copy
   * @return an independent copy
   */
  public static double[][] copy(double[][] a) {
    double[][] c = new double[a.length][];
    for (int i = 0; i < a.length; i++) {
      c[i] = a[i].clone();
    }
    return c;
  }

  /**
   * Multiplies two matrices.
   *
   * @param a left matrix (n by inner)
   * @param b right matrix (inner by m)
   * @return a * b (n by m)
   */
  public static double[][] mul(double[][] a, double[][] b) {
    int n = a.length;
    int inner = b.length;
    int m = inner == 0 ? 0 : b[0].length;
    double[][] c = new double[n][m];
    for (int i = 0; i < n; i++) {
      double[] ci = c[i];
      double[] ai = a[i];
      for (int k = 0; k < inner; k++) {
        double aik = ai[k];
        if (aik == 0.0) {
          continue;
        }
        double[] bk = b[k];
        for (int j = 0; j < m; j++) {
          ci[j] += aik * bk[j];
        }
      }
    }
    return c;
  }

  /**
   * Multiplies a matrix by a vector.
   *
   * @param a matrix
   * @param x vector (length = columns of a)
   * @return a * x (new array)
   */
  public static double[] mul(double[][] a, double[] x) {
    double[] y = new double[a.length];
    for (int i = 0; i < a.length; i++) {
      double s = 0.0;
      double[] ai = a[i];
      for (int j = 0; j < x.length; j++) {
        s += ai[j] * x[j];
      }
      y[i] = s;
    }
    return y;
  }

  /**
   * Writes a * x into out without allocating.
   *
   * @param a matrix
   * @param x vector (length = columns of a)
   * @param out result vector (length = rows of a); must not be the same array as x
   */
  public static void mulInto(double[][] a, double[] x, double[] out) {
    for (int i = 0; i < a.length; i++) {
      double s = 0.0;
      double[] ai = a[i];
      for (int j = 0; j < x.length; j++) {
        s += ai[j] * x[j];
      }
      out[i] = s;
    }
  }

  /**
   * Writes a^T * x into out without allocating or transposing.
   *
   * @param a matrix
   * @param x vector (length = rows of a)
   * @param out result vector (length = columns of a); must not be the same array as x
   */
  public static void mulTransposeInto(double[][] a, double[] x, double[] out) {
    java.util.Arrays.fill(out, 0.0);
    for (int i = 0; i < a.length; i++) {
      double xi = x[i];
      if (xi == 0.0) {
        continue;
      }
      double[] ai = a[i];
      for (int j = 0; j < out.length; j++) {
        out[j] += ai[j] * xi;
      }
    }
  }

  /**
   * Transposes a matrix.
   *
   * @param a matrix (n by m)
   * @return a^T (m by n)
   */
  public static double[][] transpose(double[][] a) {
    int n = a.length;
    int m = n == 0 ? 0 : a[0].length;
    double[][] t = new double[m][n];
    for (int i = 0; i < n; i++) {
      for (int j = 0; j < m; j++) {
        t[j][i] = a[i][j];
      }
    }
    return t;
  }

  /**
   * Adds two matrices.
   *
   * @param a first matrix
   * @param b second matrix (same size)
   * @return a + b (new matrix)
   */
  public static double[][] add(double[][] a, double[][] b) {
    double[][] c = copy(a);
    for (int i = 0; i < c.length; i++) {
      for (int j = 0; j < c[i].length; j++) {
        c[i][j] += b[i][j];
      }
    }
    return c;
  }

  /**
   * Multiplies a matrix by a scalar.
   *
   * @param a matrix
   * @param s scalar
   * @return s * a (new matrix)
   */
  public static double[][] scale(double[][] a, double s) {
    double[][] c = copy(a);
    for (double[] row : c) {
      for (int j = 0; j < row.length; j++) {
        row[j] *= s;
      }
    }
    return c;
  }

  /**
   * Dot product of two vectors.
   *
   * @param a first vector
   * @param b second vector (same length)
   * @return sum of a[i] * b[i]
   */
  public static double dot(double[] a, double[] b) {
    double s = 0.0;
    for (int i = 0; i < a.length; i++) {
      s += a[i] * b[i];
    }
    return s;
  }

  /**
   * Infinity norm of a vector.
   *
   * @param v vector
   * @return the largest absolute entry
   */
  public static double normInf(double[] v) {
    double m = 0.0;
    for (double x : v) {
      m = Math.max(m, Math.abs(x));
    }
    return m;
  }

  /**
   * Induced infinity norm of a matrix.
   *
   * @param a matrix
   * @return the largest absolute row sum
   */
  public static double normInf(double[][] a) {
    double m = 0.0;
    for (double[] row : a) {
      double s = 0.0;
      for (double x : row) {
        s += Math.abs(x);
      }
      m = Math.max(m, s);
    }
    return m;
  }

  /**
   * Cholesky factorization of a symmetric positive-definite matrix.
   *
   * @param a symmetric positive-definite matrix
   * @return lower-triangular L with a = L L^T
   * @throws IllegalArgumentException if the matrix is not positive definite
   */
  public static double[][] cholesky(double[][] a) {
    int n = a.length;
    double[][] l = new double[n][n];
    for (int i = 0; i < n; i++) {
      for (int j = 0; j <= i; j++) {
        double s = a[i][j];
        for (int k = 0; k < j; k++) {
          s -= l[i][k] * l[j][k];
        }
        if (i == j) {
          if (s <= 0.0 || Double.isNaN(s)) {
            throw new IllegalArgumentException(
                "Matrix is not positive definite (pivot " + i + " = " + s + ")");
          }
          l[i][i] = Math.sqrt(s);
        } else {
          l[i][j] = s / l[j][j];
        }
      }
    }
    return l;
  }

  /**
   * Solves (L L^T) x = b in place, overwriting b with x.
   *
   * @param l lower-triangular Cholesky factor from {@link #cholesky}
   * @param b right-hand side; replaced by the solution
   */
  public static void choleskySolveInPlace(double[][] l, double[] b) {
    int n = l.length;
    // Forward substitution: L y = b
    for (int i = 0; i < n; i++) {
      double s = b[i];
      double[] li = l[i];
      for (int k = 0; k < i; k++) {
        s -= li[k] * b[k];
      }
      b[i] = s / li[i];
    }
    // Back substitution: L^T x = y
    for (int i = n - 1; i >= 0; i--) {
      double s = b[i];
      for (int k = i + 1; k < n; k++) {
        s -= l[k][i] * b[k];
      }
      b[i] = s / l[i][i];
    }
  }

  /**
   * Inverse of a symmetric positive-definite matrix via Cholesky.
   *
   * @param a symmetric positive-definite matrix
   * @return the inverse of a
   * @throws IllegalArgumentException if the matrix is not positive definite
   */
  public static double[][] inverseSpd(double[][] a) {
    int n = a.length;
    double[][] l = cholesky(a);
    double[][] inv = new double[n][n];
    double[] col = new double[n];
    for (int j = 0; j < n; j++) {
      java.util.Arrays.fill(col, 0.0);
      col[j] = 1.0;
      choleskySolveInPlace(l, col);
      for (int i = 0; i < n; i++) {
        inv[i][j] = col[i];
      }
    }
    return inv;
  }

  /**
   * Matrix exponential using scaling and squaring with a Taylor series (fine for small matrices).
   *
   * @param a square matrix
   * @return e^a
   */
  public static double[][] expm(double[][] a) {
    int n = a.length;
    double norm = normInf(a);
    int s = 0;
    if (norm > 0.5) {
      s = (int) Math.ceil(Math.log(norm / 0.5) / Math.log(2.0));
    }
    double[][] scaled = scale(a, Math.pow(2.0, -s));
    double[][] result = identity(n);
    double[][] term = identity(n);
    for (int k = 1; k <= 20; k++) {
      term = scale(mul(term, scaled), 1.0 / k);
      result = add(result, term);
      if (normInf(term) < 1e-17) {
        break;
      }
    }
    for (int i = 0; i < s; i++) {
      result = mul(result, result);
    }
    return result;
  }

  /**
   * Result of discretizing a continuous system with a zero-order hold: x[k+1] = A x[k] + B u[k] +
   * c.
   *
   * @param a discrete state matrix
   * @param b discrete input matrix
   * @param c discrete constant term
   */
  public record DiscreteSystem(double[][] a, double[][] b, double[] c) {}

  /**
   * Discretizes dx/dt = Ac x + Bc u + cc with a zero-order hold on u over dt seconds, giving
   * x[k+1] = A x[k] + B u[k] + c.
   *
   * @param ac continuous state matrix (nx by nx)
   * @param bc continuous input matrix (nx by nu)
   * @param cc continuous constant (affine) term, length nx, or null for none
   * @param dt timestep in seconds
   * @return the discrete system
   */
  public static DiscreteSystem discretizeZoh(double[][] ac, double[][] bc, double[] cc, double dt) {
    int nx = ac.length;
    int nu = bc[0].length;
    int size = nx + nu + 1;
    double[][] m = new double[size][size];
    for (int i = 0; i < nx; i++) {
      for (int j = 0; j < nx; j++) {
        m[i][j] = ac[i][j] * dt;
      }
      for (int j = 0; j < nu; j++) {
        m[i][nx + j] = bc[i][j] * dt;
      }
      m[i][nx + nu] = (cc == null ? 0.0 : cc[i]) * dt;
    }
    double[][] e = expm(m);
    double[][] ad = new double[nx][nx];
    double[][] bd = new double[nx][nu];
    double[] cd = new double[nx];
    for (int i = 0; i < nx; i++) {
      System.arraycopy(e[i], 0, ad[i], 0, nx);
      System.arraycopy(e[i], nx, bd[i], 0, nu);
      cd[i] = e[i][nx + nu];
    }
    return new DiscreteSystem(ad, bd, cd);
  }
}
