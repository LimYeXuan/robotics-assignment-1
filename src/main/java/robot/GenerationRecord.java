package robot;

import java.util.Locale;

/** Best result found in one GA generation (angles in radians). */
public record GenerationRecord(int generation, double q1, double q2,
                               double x, double y, double error) {

    public static String header() {
        return String.format(Locale.US, "%-5s %10s %10s %10s %10s %12s",
                "Gen", "q1(deg)", "q2(deg)", "x", "y", "error");
    }

    @Override
    public String toString() {
        return String.format(Locale.US, "%-5d %10.4f %10.4f %10.5f %10.5f %12.6f",
                generation, Math.toDegrees(q1), Math.toDegrees(q2), x, y, error);
    }
}
