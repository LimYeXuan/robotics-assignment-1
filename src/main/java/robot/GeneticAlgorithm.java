package robot;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Random;

/**
 * Genetic algorithm that searches for joint angles (q1, q2) so that the
 * end-effector computed by forward kinematics lands on a target point.
 *
 * Design choices:
 *  - Chromosome : two real-valued genes [q1, q2] in radians
 *  - Fitness    : Euclidean distance to the target (minimise)
 *  - Selection  : tournament selection
 *  - Crossover  : uniform crossover (each gene is taken from either parent)
 *  - Mutation   : Gaussian random perturbation whose size (sigma) shrinks
 *                 exponentially over the generations (coarse search first, fine search later)
 *  - Elitism    : the best few individuals are copied unchanged into the
 *                 next generation, so the best error never gets worse
 */
public class GeneticAlgorithm {

    // ---- GA parameters (all adjustable) ----
    private int populationSize = 100;
    private int generations = 300;
    private double crossoverRate = 0.8;
    private double mutationRate = 0.2;      // probability per gene
    private int tournamentSize = 3;
    private int eliteCount = 2;
    private double initialSigma = 0.5;      // radians, starting mutation size
    private double sigmaDecay = 0.96;       // sigma is multiplied by this every generation
    private double minSigma = 1e-5;         // radians, smallest mutation size
    private double stopTolerance = 1e-4;    // stop early once error < this

    private final RobotArm2D arm;
    private final Random rng;

    public GeneticAlgorithm(RobotArm2D arm) {
        this(arm, new Random());
    }

    /** Pass a seeded Random (e.g. new Random(42)) for reproducible runs. */
    public GeneticAlgorithm(RobotArm2D arm, Random rng) {
        this.arm = arm;
        this.rng = rng;
    }

    // ---- setters so the UI / runner can change the parameters ----
    public void setPopulationSize(int v) { populationSize = Math.max(4, v); }
    public void setGenerations(int v) { generations = Math.max(1, v); }
    public void setCrossoverRate(double v) { crossoverRate = v; }
    public void setMutationRate(double v) { mutationRate = v; }
    public void setTournamentSize(int v) { tournamentSize = Math.max(1, v); }
    public void setEliteCount(int v) { eliteCount = Math.max(0, v); }
    public void setStopTolerance(double v) { stopTolerance = v; }
    public void setSigmaDecay(double v) { sigmaDecay = v; }

    public int getPopulationSize() { return populationSize; }
    public int getGenerations() { return generations; }
    public double getCrossoverRate() { return crossoverRate; }
    public double getMutationRate() { return mutationRate; }
    public int getTournamentSize() { return tournamentSize; }
    public int getEliteCount() { return eliteCount; }
    public double getInitialSigma() { return initialSigma; }
    public double getSigmaDecay() { return sigmaDecay; }
    public double getStopTolerance() { return stopTolerance; }

    /**
     * Run the GA for the target (tx, ty).
     * @return the best individual of every generation (generation 1 = random start)
     */
    public List<GenerationRecord> run(double tx, double ty) {
        List<GenerationRecord> history = new ArrayList<>();

        // 1. random initial population
        List<Individual> pop = new ArrayList<>();
        for (int i = 0; i < populationSize; i++) {
            pop.add(new Individual(randomAngle(), randomAngle()));
        }

        for (int gen = 1; gen <= generations; gen++) {
            // 2. evaluate fitness of everyone
            for (Individual ind : pop) {
                ind.fitness = arm.distanceTo(ind.q1(), ind.q2(), tx, ty);
            }
            pop.sort(Comparator.comparingDouble(ind -> ind.fitness));

            // 3. record the best of this generation
            Individual best = pop.get(0);
            double[] p = arm.endEffector(best.q1(), best.q2());
            history.add(new GenerationRecord(gen, best.q1(), best.q2(), p[0], p[1], best.fitness));

            // 4. stop if good enough (or if this was the last generation)
            if (best.fitness < stopTolerance || gen == generations) break;

            // 5. build the next generation
            double sigma = Math.max(minSigma, initialSigma * Math.pow(sigmaDecay, gen));
            List<Individual> next = new ArrayList<>();

            // elitism: copy the best individuals straight over
            for (int i = 0; i < Math.min(eliteCount, populationSize); i++) {
                next.add(new Individual(pop.get(i).genes));
            }

            while (next.size() < populationSize) {
                Individual parentA = tournament(pop);
                Individual parentB = tournament(pop);
                double[] childA = parentA.genes.clone();
                double[] childB = parentB.genes.clone();

                if (rng.nextDouble() < crossoverRate) {
                    uniformCrossover(childA, childB);
                }
                mutate(childA, sigma);
                mutate(childB, sigma);

                next.add(new Individual(childA));
                if (next.size() < populationSize) next.add(new Individual(childB));
            }
            pop = next;
        }
        return history;
    }

    // ------------------------------------------------------------------
    // GA operators
    // ------------------------------------------------------------------

    /** Tournament selection: pick k random individuals, return the fittest. */
    private Individual tournament(List<Individual> pop) {
        Individual best = pop.get(rng.nextInt(pop.size()));
        for (int i = 1; i < tournamentSize; i++) {
            Individual challenger = pop.get(rng.nextInt(pop.size()));
            if (challenger.fitness < best.fitness) best = challenger;
        }
        return best;
    }

    /** Uniform crossover: for each gene, swap it between the two children with 50% chance. */
    private void uniformCrossover(double[] a, double[] b) {
        for (int i = 0; i < a.length; i++) {
            if (rng.nextBoolean()) {
                double tmp = a[i];
                a[i] = b[i];
                b[i] = tmp;
            }
        }
    }

    /** Random perturbation: add Gaussian noise (std-dev sigma) to each gene with probability mutationRate. */
    private void mutate(double[] genes, double sigma) {
        for (int i = 0; i < genes.length; i++) {
            if (rng.nextDouble() < mutationRate) {
                genes[i] = wrap(genes[i] + rng.nextGaussian() * sigma);
            }
        }
    }

    private double randomAngle() {
        return (rng.nextDouble() * 2 - 1) * Math.PI;
    }

    /** Keep an angle inside [-PI, PI]. */
    private static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
