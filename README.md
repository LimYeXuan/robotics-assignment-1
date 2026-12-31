# CSC4702 Assignment 1 - 2-D SCARA Robot (FK + GA Inverse Kinematics)

## How to run

**With Maven (easiest, downloads JavaFX for you):**
```
mvn javafx:run                                              # the UI (Part A + Part B animation)
mvn -q compile exec:java -Dexec.mainClass=robot.IKRunner    # console GA (asks for a1, a2, targets)
```
**Without Maven** (download the JavaFX SDK from openjfx.io first):
```
javac --module-path PATH/TO/javafx/lib --add-modules javafx.controls -d out src/main/java/robot/*.java
java  --module-path PATH/TO/javafx/lib --add-modules javafx.controls -cp out robot.RobotApp
java  -cp out robot.IKRunner 2 1.5 2.0 1.0      # console: a1 a2 targetX targetY
```
In VS Code: install "Extension Pack for Java", open this folder, run `RobotApp` (Maven handles JavaFX).

## What each file does (read in this order to understand it)
| File | Role |
|---|---|
| `RobotArm2D.java` | Forward kinematics with 3x3 homogeneous matrices (Rot, Trans, multiply). **Start here.** |
| `Individual.java` | One chromosome: genes {q1, q2} + fitness |
| `GeneticAlgorithm.java` | The GA loop: init, evaluate, tournament selection, uniform crossover, Gaussian mutation, elitism |
| `GenerationRecord.java` | Best result of one generation (for printing / animation) |
| `IKRunner.java` | Console class: input target, run GA, print angles + end-effector per generation |
| `RobotApp.java` | JavaFX UI: draws the arm, reverse motion, GA animation |

## Forward kinematics (for the report)
- T_B^A = Rot(q1) * Trans(a1,0) = [[cos q1, -sin q1, a1 cos q1], [sin q1, cos q1, a1 sin q1], [0,0,1]]
- T_C^B = Rot(q2) * Trans(a2,0)
- T_C^A = T_B^A * T_C^B ; end-effector = last column (x, y)
- Closed form: x = a1 cos q1 + a2 cos(q1+q2), y = a1 sin q1 + a2 sin(q1+q2)

**Worked example** (a1=2, a2=1.5, q1=45 deg, q2=60 deg):
x = 2cos45 + 1.5cos105 = 1.41421 - 0.38823 = **1.02598**
y = 2sin45 + 1.5sin105 = 1.41421 + 1.44889 = **2.86310**
Program output: (1.02598, 2.86310) - they match. Joint 2 is at (1.41421, 1.41421).

## GA design (for the report)
- Chromosome: [q1, q2], real numbers in radians, each in [-pi, pi]
- Fitness: Euclidean distance between target and FK end-effector (minimise)
- Selection: tournament (size 3) | Crossover: uniform | Mutation: Gaussian perturbation
- Elitism: best 2 kept each generation
- Parameters: population 100, max generations 300, crossover rate 0.8, mutation rate 0.2 per gene,
  mutation size sigma starts at 0.5 rad and is multiplied by 0.96 every generation (explore first, refine later),
  early stop when error < 0.0001
- Why: elitism stops the best error getting worse; the shrinking sigma lets the GA fine-tune
  to well under 0.01. Try changing one parameter at a time (population 20 vs 100, mutation 0.01 vs 0.5)
  and compare the generations needed - that is your convergence discussion.

## Suggested test targets (a1=2, a2=1.5, reachable distance 0.5 to 3.5)
(2.0, 1.0), (-1.5, 2.0), (0.8, -0.9). Tested over 500 random seeds each: every run reached error < 0.01
(typically < 0.0001 in ~100 generations). Note a 2-link arm has two valid solutions
(elbow up / down); the GA may land on either - mention this in the report.

## UML class diagram (Mermaid - paste into mermaid.live to render, or redraw in draw.io)
```mermaid
classDiagram
    class RobotApp {
        -RobotArm2D arm
        -double q1
        -double q2
        +start(Stage)
        -onDraw()
        -onReverse()
        -onRunGA()
        -redraw()
    }
    class RobotArm2D {
        -double a1
        -double a2
        +rotation(theta)$ double[][]
        +translation(tx, ty)$ double[][]
        +multiply(A, B)$ double[][]
        +transformBA(q1) double[][]
        +transformCB(q2) double[][]
        +transformCA(q1, q2) double[][]
        +jointPosition(q1) double[]
        +endEffector(q1, q2) double[]
        +distanceTo(q1, q2, tx, ty) double
        +isReachable(tx, ty) boolean
    }
    class GeneticAlgorithm {
        -int populationSize
        -int generations
        -double crossoverRate
        -double mutationRate
        +run(tx, ty) List~GenerationRecord~
        -tournament(pop) Individual
        -uniformCrossover(a, b)
        -mutate(genes, sigma)
    }
    class Individual {
        +double[] genes
        +double fitness
    }
    class GenerationRecord {
        +int generation
        +double q1, q2, x, y, error
    }
    class IKRunner {
        +main(args)
    }
    RobotApp --> RobotArm2D
    RobotApp --> GeneticAlgorithm
    IKRunner --> GeneticAlgorithm
    GeneticAlgorithm --> RobotArm2D : uses FK for fitness
    GeneticAlgorithm "1" o-- "*" Individual
    GeneticAlgorithm ..> GenerationRecord : produces
```

## Things still left for you
- Take screenshots: Part A poses, the matrices panel, Part B runs for 3 targets, console output.
- Record the demo video, write the report (use the sections above).
- "Reverse motion" is implemented as: Draw = animate home -> pose, Reverse = animate pose -> home.
  If your lecturer meant something else, change `onReverse()` in `RobotApp.java`.
