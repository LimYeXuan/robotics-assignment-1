package robot;

import java.util.List;
import java.util.Locale;
import java.util.Scanner;

/**
 * Console program for Part B.
 * Inputs a target (x, y), runs the GA, and prints the joint angles and the
 * resulting end-effector position for EVERY generation.
 *
 * Usage:   java robot.IKRunner                 (asks for a1, a2 and targets)
 *          java robot.IKRunner 2 1.5 2.0 1.0   (a1 a2 targetX targetY)
 */
public class IKRunner {

    public static void main(String[] args) {
        Scanner in = new Scanner(System.in).useLocale(Locale.US);

        double a1, a2;
        if (args.length >= 4) {
            a1 = Double.parseDouble(args[0]);
            a2 = Double.parseDouble(args[1]);
            runOnce(new RobotArm2D(a1, a2), Double.parseDouble(args[2]), Double.parseDouble(args[3]));
            return;
        }

        System.out.print("Length of arm 1 (a1): ");
        a1 = in.nextDouble();
        System.out.print("Length of arm 2 (a2): ");
        a2 = in.nextDouble();
        RobotArm2D arm = new RobotArm2D(a1, a2);
        System.out.printf(Locale.US, "Reachable distance from base: %.3f to %.3f%n",
                Math.abs(a1 - a2), a1 + a2);

        while (true) {
            System.out.print("\nTarget x (or 'q' to quit): ");
            String s = in.next();
            if (s.equalsIgnoreCase("q")) break;
            double tx = Double.parseDouble(s);
            System.out.print("Target y: ");
            double ty = in.nextDouble();
            runOnce(arm, tx, ty);
        }
    }

    private static void runOnce(RobotArm2D arm, double tx, double ty) {
        if (!arm.isReachable(tx, ty)) {
            System.out.println("WARNING: target is outside the arm's reachable area.");
        }
        GeneticAlgorithm ga = new GeneticAlgorithm(arm);
        List<GenerationRecord> history = ga.run(tx, ty);

        System.out.printf(Locale.US,
                "%nTarget = (%.3f, %.3f) | a1=%.2f a2=%.2f | pop=%d, crossover=%.2f, mutation=%.2f, max gens=%d%n",
                tx, ty, arm.getA1(), arm.getA2(), ga.getPopulationSize(),
                ga.getCrossoverRate(), ga.getMutationRate(), ga.getGenerations());
        System.out.println(GenerationRecord.header());
        for (GenerationRecord r : history) System.out.println(r);

        GenerationRecord last = history.get(history.size() - 1);
        System.out.printf(Locale.US,
                "%nFINAL: q1=%.4f deg, q2=%.4f deg -> end-effector (%.5f, %.5f), error=%.6f %s%n",
                Math.toDegrees(last.q1()), Math.toDegrees(last.q2()), last.x(), last.y(), last.error(),
                last.error() < 0.01 ? "[PASS: error < 0.01]" : "[FAIL: error >= 0.01]");
    }
}
