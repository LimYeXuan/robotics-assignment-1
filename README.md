# CCS4702 Assignment 1: Forward and Inverse Kinematics

A two-link planar (2-D SCARA) robot arm in Java and JavaFX. CCS4702 Robotic System Development, Semester 1 2026/2027, Universiti Putra Malaysia.

- **Part A:** forward kinematics with homogeneous transformation matrices, with forward and reverse motion.
- **Part B:** inverse kinematics with a genetic algorithm (GA).

No built-in kinematics or inverse kinematics solver is used.

## Group members

| Name | Matric ID |
|---|---|
| Mohamad Arif Iskandar bin Zulzaini | 231616 |
| Sanjay Kumar a/l Sasikumar | 230103 |
| Chong Zi Xuan | 230462 |
| Lim Ye Xuan | 230847 |
| Mah Cai Ying | 228636 |

Lecturer: Ts. Dr. Nazleen Syahira binti Mohd Suhaimi

## How to run

User interface:

```
mvn javafx:run
```

Without Maven, run the class `robot.Launcher` from an IDE with the JavaFX library added to the project.

Console GA (arguments: a1, a2, target x, target y) and report experiments. Compile first:

```
javac -d out src/main/java/robot/RobotArm2D.java src/main/java/robot/Individual.java src/main/java/robot/GenerationRecord.java src/main/java/robot/GeneticAlgorithm.java src/main/java/robot/IKRunner.java src/main/java/robot/ReportExperiments.java
java -cp out robot.IKRunner 2 1.5 2.0 1.0
java -cp out robot.ReportExperiments
```

`ReportExperiments` runs the seeded experiments in the report and writes the per-generation results to `traces.csv`.

## Source files (`src/main/java/robot`)

| File | Role |
|---|---|
| `RobotArm2D.java` | Transformation matrices, forward kinematics, distance and reachability |
| `Individual.java` | One chromosome (two joint angles) and its fitness |
| `GeneticAlgorithm.java` | Initialisation, selection, crossover, mutation and elitism |
| `GenerationRecord.java` | Best result of each generation |
| `IKRunner.java` | Console program for Part B |
| `RobotApp.java` | JavaFX interface and animation |
| `Launcher.java` | Starts `RobotApp` from an IDE |
| `ReportExperiments.java` | Reproduces the report's experiments |

## Forward kinematics

```
T_AB = Rot(q1) * Trans(a1, 0)
T_BC = Rot(q2) * Trans(a2, 0)
T_AC = T_AB * T_BC

x = a1 cos q1 + a2 cos(q1 + q2)
y = a1 sin q1 + a2 sin(q1 + q2)
```

The defaults are a1 = 2 and a2 = 1.5. Angles are entered in degrees and calculated in radians. Reverse motion animates the arm from its current pose back to the home position (0°, 0°).

## Genetic algorithm

| Setting | Value |
|---|---|
| Chromosome | [q1, q2], each in [-π, π] |
| Fitness | Euclidean distance to the target (minimised) |
| Population | 100 |
| Selection | Tournament, size 3 |
| Crossover | Uniform, rate 0.8 |
| Mutation | Gaussian, rate 0.2 per gene |
| Mutation step | Starts at 0.5 rad, × 0.96 per generation, minimum 0.00001 |
| Elitism | 2 individuals |
| Stop | Error below 0.0001, or 300 generations |

## Results

Seeded runs (seed 42), required error below 0.01:

| Target | Final error | Stopped at generation |
|---|---|---|
| (2, 1) | 3.97 × 10⁻⁵ | 90 |
| (-1.5, 2) | 7.10 × 10⁻⁵ | 127 |
| (0.8, -0.9) | 3.61 × 10⁻⁵ | 73 |

The JavaFX program is unseeded, so its results differ between runs and may use the other elbow configuration.