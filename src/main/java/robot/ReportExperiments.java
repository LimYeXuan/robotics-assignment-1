package robot;

import java.io.IOException;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Random;
import java.util.function.Consumer;

/**
 * Seeded experiments for Section 4 of the report (a1 = 2, a2 = 1.5).
 * Prints Table 4.1 (seed 42), Table 4.2 (500 seeds per target) and
 * Table 4.3 (parameter sensitivity, 300 seeds per row), and writes the
 * seed-42 per-generation traces to traces.csv.
 *
 * Usage: java -cp out robot.ReportExperiments
 */
public class ReportExperiments {

    private static final double PASS = 0.01;
    private static final long FIRST_SEED = 1000;
    private static final RobotArm2D ARM = new RobotArm2D(2.0, 1.5);

    private static int increases = 0;   // elitism check (runs with elites only)

    public static void main(String[] args) throws IOException {
        seededRuns();
        robustness();
        sensitivity();
        System.out.println("\nRuns where the best error increased between generations: " + increases);
    }

    // ---- Table 4.1 and traces.csv ----
    private static void seededRuns() throws IOException {
        double[][] targets = { {2, 1}, {-1.5, 2}, {0.8, -0.9}, {3.5, 0} };
        System.out.println("Table 4.1: seed 42 (the last row is the boundary target of Figure 4.1)");
        try (PrintWriter csv = new PrintWriter("traces.csv", "UTF-8")) {
            csv.println("target_x,target_y,generation,q1_deg,q2_deg,x,y,error");
            for (double[] t : targets) {
                List<GenerationRecord> h = new GeneticAlgorithm(ARM, new Random(42)).run(t[0], t[1]);
                for (GenerationRecord r : h) {
                    csv.printf(Locale.US, "%.3f,%.3f,%d,%.4f,%.4f,%.6f,%.6f,%.8f%n",
                            t[0], t[1], r.generation(), Math.toDegrees(r.q1()), Math.toDegrees(r.q2()),
                            r.x(), r.y(), r.error());
                }
                GenerationRecord last = h.get(h.size() - 1);
                System.out.printf(Locale.US,
                        "(%.1f, %.1f)  q1=%.4f  q2=%.4f  FK=(%.6f, %.6f)  error=%.2e  stopped=%d  first<0.01=%d%n",
                        t[0], t[1], Math.toDegrees(last.q1()), Math.toDegrees(last.q2()),
                        last.x(), last.y(), last.error(), last.generation(), firstPass(h));
            }
        }
    }

    // ---- Table 4.2 ----
    private static void robustness() {
        double[][] targets = { {2, 1}, {-1.5, 2}, {0.8, -0.9}, {3.5, 0}, {0.5, 0}, {0, 3} };
        System.out.println("\nTable 4.2: 500 seeds per target");
        for (double[] t : targets) {
            report(String.format(Locale.US, "(%.1f, %.1f)", t[0], t[1]), t[0], t[1], 500, ga -> { });
        }
    }

    // ---- Table 4.3 and the boundary-target checks of Section 4.3 ----
    private static void sensitivity() {
        System.out.println("\nTable 4.3: target (2, 1), 300 seeds per row");
        row("Baseline", ga -> { });
        for (int v : new int[] {10, 20, 50, 200}) row("Population = " + v, ga -> ga.setPopulationSize(v));
        for (double v : new double[] {0, 0.01, 0.05, 0.5, 1.0}) row("Mutation rate = " + v, ga -> ga.setMutationRate(v));
        for (double v : new double[] {0, 1.0}) row("Crossover rate = " + v, ga -> ga.setCrossoverRate(v));
        for (int v : new int[] {0, 5}) row("Elitism = " + v, ga -> ga.setEliteCount(v));
        for (double v : new double[] {1.0, 0.90}) row("Sigma decay = " + v, ga -> ga.setSigmaDecay(v));
        for (int v : new int[] {1, 7}) row("Tournament size = " + v, ga -> ga.setTournamentSize(v));

        System.out.println("\nBoundary target (3.5, 0), 300 seeds per row");
        report("Baseline", 3.5, 0, 300, ga -> { });
        report("Sigma decay = 0.9", 3.5, 0, 300, ga -> ga.setSigmaDecay(0.90));
        report("Population = 20", 3.5, 0, 300, ga -> ga.setPopulationSize(20));
    }

    private static void row(String name, Consumer<GeneticAlgorithm> change) {
        report(name, 2, 1, 300, change);
    }

    /** Run many seeds and print success rate, generations to pass and mean final error. */
    private static void report(String name, double tx, double ty, int runs, Consumer<GeneticAlgorithm> change) {
        List<Integer> gens = new ArrayList<>();
        double errorSum = 0;
        for (int i = 0; i < runs; i++) {
            GeneticAlgorithm ga = new GeneticAlgorithm(ARM, new Random(FIRST_SEED + i));
            change.accept(ga);
            List<GenerationRecord> h = ga.run(tx, ty);
            if (ga.getEliteCount() > 0 && !neverIncreases(h)) increases++;
            errorSum += h.get(h.size() - 1).error();
            int g = firstPass(h);
            if (g > 0) gens.add(g);
        }
        Collections.sort(gens);
        String stats = "n/a";
        if (gens.size() >= runs / 10) {          // too few passes to average: n/a
            int n = gens.size();
            int median = gens.get(n / 2);       // upper median for an even count
            double mean = gens.stream().mapToInt(Integer::intValue).average().orElse(0);
            stats = String.format(Locale.US, "mean=%.1f  median=%d  worst=%d", mean, median, gens.get(n - 1));
        }
        System.out.printf(Locale.US, "%-22s pass=%.1f%%  %s  meanFinalError=%.2e%n",
                name, 100.0 * gens.size() / runs, stats, errorSum / runs);
    }

    private static boolean neverIncreases(List<GenerationRecord> history) {
        for (int i = 1; i < history.size(); i++) {
            if (history.get(i).error() > history.get(i - 1).error()) return false;
        }
        return true;
    }

    /** First generation with error below 0.01, or -1 if never. */
    private static int firstPass(List<GenerationRecord> history) {
        for (GenerationRecord r : history) {
            if (r.error() < PASS) return r.generation();
        }
        return -1;
    }
}
