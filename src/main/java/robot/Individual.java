package robot;

/**
 * One candidate solution (a "chromosome").
 * Genes = {q1, q2} as real numbers in radians, each within [-PI, PI].
 * Fitness = Euclidean distance between target and FK position (LOWER IS BETTER).
 */
public class Individual {
    public final double[] genes;
    public double fitness = Double.MAX_VALUE;

    public Individual(double q1, double q2) {
        this.genes = new double[] { q1, q2 };
    }

    public Individual(double[] genes) {
        this.genes = genes.clone();
    }

    public double q1() { return genes[0]; }
    public double q2() { return genes[1]; }
}
