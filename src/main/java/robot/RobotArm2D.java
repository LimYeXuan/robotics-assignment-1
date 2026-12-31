package robot;

/**
 * A simple 2-D planar 2-link (SCARA-style) robot arm.
 *
 * Frames (see the assignment figure):
 *   {A} = base frame, at the first joint (fixed, where q1 rotates)
 *   {B} = frame at the second joint (where q2 rotates), a1 away from {A}
 *   {C} = end-effector frame, a2 away from {B}
 *
 * All kinematics is done by hand with 3x3 homogeneous transformation
 * matrices (no external robotics library). Angles are in RADIANS.
 */
public class RobotArm2D {

    private final double a1; // length of link 1
    private final double a2; // length of link 2

    public RobotArm2D(double a1, double a2) {
        this.a1 = a1;
        this.a2 = a2;
    }

    public double getA1() { return a1; }
    public double getA2() { return a2; }

    // ------------------------------------------------------------------
    // Basic 3x3 homogeneous matrix building blocks
    // ------------------------------------------------------------------

    /** Pure rotation by theta about the origin:  [c -s 0; s c 0; 0 0 1] */
    public static double[][] rotation(double theta) {
        double c = Math.cos(theta), s = Math.sin(theta);
        return new double[][] {
            { c, -s, 0 },
            { s,  c, 0 },
            { 0,  0, 1 }
        };
    }

    /** Pure translation by (tx, ty):  [1 0 tx; 0 1 ty; 0 0 1] */
    public static double[][] translation(double tx, double ty) {
        return new double[][] {
            { 1, 0, tx },
            { 0, 1, ty },
            { 0, 0, 1 }
        };
    }

    /** Standard matrix product A * B (both 3x3). */
    public static double[][] multiply(double[][] A, double[][] B) {
        double[][] R = new double[3][3];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                for (int k = 0; k < 3; k++)
                    R[i][j] += A[i][k] * B[k][j];
        return R;
    }

    // ------------------------------------------------------------------
    // Forward kinematics
    // ------------------------------------------------------------------

    /**
     * T_B^A : pose of frame {B} (second joint) seen from base frame {A}.
     * = Rot(q1) * Trans(a1, 0)
     * Resulting matrix: [cos q1, -sin q1, a1 cos q1; sin q1, cos q1, a1 sin q1; 0 0 1]
     */
    public double[][] transformBA(double q1) {
        return multiply(rotation(q1), translation(a1, 0));
    }

    /**
     * T_C^B : pose of frame {C} (end-effector) seen from frame {B}.
     * = Rot(q2) * Trans(a2, 0)
     */
    public double[][] transformCB(double q2) {
        return multiply(rotation(q2), translation(a2, 0));
    }

    /** T_C^A = T_B^A * T_C^B : end-effector pose seen from the base frame. */
    public double[][] transformCA(double q1, double q2) {
        return multiply(transformBA(q1), transformCB(q2));
    }

    /** Position (x, y) of the second joint. It is the last column of T_B^A. */
    public double[] jointPosition(double q1) {
        double[][] T = transformBA(q1);
        return new double[] { T[0][2], T[1][2] };
    }

    /** Position (x, y) of the end-effector. It is the last column of T_C^A. */
    public double[] endEffector(double q1, double q2) {
        double[][] T = transformCA(q1, q2);
        return new double[] { T[0][2], T[1][2] };
    }

    // ------------------------------------------------------------------
    // Helpers used by the GA / UI
    // ------------------------------------------------------------------

    /** Euclidean distance from the FK end-effector position to (tx, ty). */
    public double distanceTo(double q1, double q2, double tx, double ty) {
        double[] p = endEffector(q1, q2);
        return Math.hypot(p[0] - tx, p[1] - ty);
    }

    /** A target is reachable if |a1-a2| <= distance from base <= a1+a2. */
    public boolean isReachable(double tx, double ty) {
        double d = Math.hypot(tx, ty);
        return d >= Math.abs(a1 - a2) - 1e-9 && d <= a1 + a2 + 1e-9;
    }

    /** Pretty-print a 3x3 matrix (for the UI and for the report). */
    public static String matrixToString(double[][] M) {
        StringBuilder sb = new StringBuilder();
        for (double[] row : M) {
            sb.append(String.format(java.util.Locale.US, "[ %8.4f %8.4f %8.4f ]%n", row[0], row[1], row[2]));
        }
        return sb.toString();
    }
}
