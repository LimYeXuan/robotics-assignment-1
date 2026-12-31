package robot;

import javafx.animation.AnimationTimer;
import javafx.animation.KeyFrame;
import javafx.animation.Timeline;
import javafx.application.Application;
import javafx.geometry.Insets;
import javafx.scene.Scene;
import javafx.scene.canvas.Canvas;
import javafx.scene.canvas.GraphicsContext;
import javafx.scene.control.Button;
import javafx.scene.control.Label;
import javafx.scene.control.Tab;
import javafx.scene.control.TabPane;
import javafx.scene.control.TextArea;
import javafx.scene.control.TextField;
import javafx.scene.layout.BorderPane;
import javafx.scene.layout.GridPane;
import javafx.scene.layout.Pane;
import javafx.scene.layout.VBox;
import javafx.scene.paint.Color;
import javafx.scene.text.Font;
import javafx.stage.Stage;
import javafx.util.Duration;

import java.util.List;
import java.util.Locale;

/**
 * JavaFX user interface.
 *   Tab "Part A": enter q1, q2 (degrees), a1, a2 -> draw the pose, reverse the motion.
 *   Tab "Part B": enter a target (x, y) -> run the GA and animate the best arm of every generation.
 * All maths lives in RobotArm2D / GeneticAlgorithm; this class only draws and handles input.
 */
public class RobotApp extends Application {

    // ---- state shared by drawing code ----
    private RobotArm2D arm = new RobotArm2D(2.0, 1.5);
    private double q1 = 0, q2 = 0;      // pose currently shown on the canvas (radians)
    private double[] target = null;     // {x, y} of GA target, or null
    private AnimationTimer poseAnim;    // Part A animation
    private Timeline gaAnim;            // Part B animation

    // ---- widgets ----
    private final Canvas canvas = new Canvas(700, 700);
    private final TextField a1Field = new TextField("2.0");
    private final TextField a2Field = new TextField("1.5");
    private final TextField q1Field = new TextField("45");
    private final TextField q2Field = new TextField("60");
    private final TextArea matrixArea = monoArea(14);

    private final TextField txField = new TextField("2.0");
    private final TextField tyField = new TextField("1.0");
    private final TextField popField = new TextField("100");
    private final TextField genField = new TextField("300");
    private final TextField crossField = new TextField("0.8");
    private final TextField mutField = new TextField("0.2");
    private final TextArea gaLog = monoArea(14);

    private final Label status = new Label("Ready.");

    // =====================================================================
    // Window setup
    // =====================================================================
    @Override
    public void start(Stage stage) {
        // canvas fills the centre and redraws when resized
        Pane holder = new Pane(canvas);
        canvas.widthProperty().bind(holder.widthProperty());
        canvas.heightProperty().bind(holder.heightProperty());
        canvas.widthProperty().addListener((o, a, b) -> redraw());
        canvas.heightProperty().addListener((o, a, b) -> redraw());

        // shared arm-length inputs
        GridPane lengths = new GridPane();
        lengths.setHgap(8);
        lengths.setVgap(6);
        lengths.addRow(0, new Label("a1 (arm 1 length):"), a1Field);
        lengths.addRow(1, new Label("a2 (arm 2 length):"), a2Field);

        TabPane tabs = new TabPane(buildPartATab(), buildPartBTab());
        tabs.setTabClosingPolicy(TabPane.TabClosingPolicy.UNAVAILABLE);
        tabs.getSelectionModel().selectedItemProperty().addListener((o, a, b) -> {
            stopAnimations();
            if (b != null && b.getText().startsWith("Part A")) target = null;
            redraw();
        });

        status.setWrapText(true);
        VBox left = new VBox(10, new Label("Robot arm settings"), lengths, tabs, status);
        left.setPadding(new Insets(10));
        left.setPrefWidth(420);

        BorderPane root = new BorderPane();
        root.setLeft(left);
        root.setCenter(holder);

        stage.setTitle("2-D SCARA Robot Arm - Forward & Inverse Kinematics");
        stage.setScene(new Scene(root, 1150, 760));
        stage.show();

        updateMatrixText();
        redraw();
    }

    // =====================================================================
    // Part A tab: forward kinematics
    // =====================================================================
    private Tab buildPartATab() {
        GridPane form = new GridPane();
        form.setHgap(8);
        form.setVgap(6);
        form.addRow(0, new Label("q1 (degrees):"), q1Field);
        form.addRow(1, new Label("q2 (degrees):"), q2Field);

        Button drawBtn = new Button("Draw pose");
        drawBtn.setOnAction(e -> onDraw());
        Button reverseBtn = new Button("Reverse motion");
        reverseBtn.setOnAction(e -> onReverse());

        VBox box = new VBox(8, form, new javafx.scene.layout.HBox(8, drawBtn, reverseBtn),
                new Label("Transformation matrices & positions:"), matrixArea);
        box.setPadding(new Insets(8));
        VBox.setVgrow(matrixArea, javafx.scene.layout.Priority.ALWAYS);
        return new Tab("Part A: FK", box);
    }

    /** Draw pose: animate from the home pose (0, 0) to the entered angles. */
    private void onDraw() {
        if (!readArm()) return;
        try {
            double tq1 = Math.toRadians(Double.parseDouble(q1Field.getText().trim()));
            double tq2 = Math.toRadians(Double.parseDouble(q2Field.getText().trim()));
            target = null;
            status.setText("Drawing pose...");
            animatePose(0, 0, tq1, tq2);
        } catch (NumberFormatException ex) {
            status.setText("Please enter valid numbers for q1 and q2.");
        }
    }

    /** Reverse motion: animate from the current pose back to the home pose (0, 0). */
    private void onReverse() {
        if (!readArm()) return;
        target = null;
        status.setText("Reversing motion...");
        animatePose(q1, q2, 0, 0);
    }

    /** Smoothly move the arm from one pose to another (1.2 seconds). */
    private void animatePose(double fromQ1, double fromQ2, double toQ1, double toQ2) {
        stopAnimations();
        final long[] t0 = { -1 };
        poseAnim = new AnimationTimer() {
            @Override
            public void handle(long now) {
                if (t0[0] < 0) t0[0] = now;
                double t = Math.min(1.0, (now - t0[0]) / 1.2e9);
                double s = t * t * (3 - 2 * t); // ease in/out
                q1 = fromQ1 + (toQ1 - fromQ1) * s;
                q2 = fromQ2 + (toQ2 - fromQ2) * s;
                redraw();
                if (t >= 1.0) {
                    stop();
                    updateMatrixText();
                    status.setText("Done.");
                }
            }
        };
        poseAnim.start();
    }

    // =====================================================================
    // Part B tab: genetic algorithm
    // =====================================================================
    private Tab buildPartBTab() {
        GridPane form = new GridPane();
        form.setHgap(8);
        form.setVgap(6);
        form.addRow(0, new Label("Target x:"), txField);
        form.addRow(1, new Label("Target y:"), tyField);
        form.addRow(2, new Label("Population size:"), popField);
        form.addRow(3, new Label("Max generations:"), genField);
        form.addRow(4, new Label("Crossover rate:"), crossField);
        form.addRow(5, new Label("Mutation rate:"), mutField);

        Button runBtn = new Button("Run GA & animate");
        runBtn.setOnAction(e -> onRunGA());

        VBox box = new VBox(8, form, runBtn, new Label("Best individual per generation:"), gaLog);
        box.setPadding(new Insets(8));
        VBox.setVgrow(gaLog, javafx.scene.layout.Priority.ALWAYS);
        return new Tab("Part B: GA IK", box);
    }

    private void onRunGA() {
        if (!readArm()) return;
        double tx, ty, cross, mut;
        int pop, gens;
        try {
            tx = Double.parseDouble(txField.getText().trim());
            ty = Double.parseDouble(tyField.getText().trim());
            pop = Integer.parseInt(popField.getText().trim());
            gens = Integer.parseInt(genField.getText().trim());
            cross = Double.parseDouble(crossField.getText().trim());
            mut = Double.parseDouble(mutField.getText().trim());
        } catch (NumberFormatException ex) {
            status.setText("Please enter valid numbers in all GA fields.");
            return;
        }

        GeneticAlgorithm ga = new GeneticAlgorithm(arm);
        ga.setPopulationSize(pop);
        ga.setGenerations(gens);
        ga.setCrossoverRate(cross);
        ga.setMutationRate(mut);
        List<GenerationRecord> history = ga.run(tx, ty);   // the GA itself is fast

        stopAnimations();
        target = new double[] { tx, ty };
        gaLog.clear();
        gaLog.appendText(GenerationRecord.header() + "\n");
        if (!arm.isReachable(tx, ty)) {
            status.setText("Warning: target is outside the reachable area, so error cannot reach 0.");
        } else {
            status.setText("Running GA animation...");
        }

        // replay the recorded generations as an animation (one frame every 30 ms)
        int[] i = { 0 };
        gaAnim = new Timeline(new KeyFrame(Duration.millis(30), e -> {
            GenerationRecord r = history.get(i[0]++);
            q1 = r.q1();
            q2 = r.q2();
            gaLog.appendText(r + "\n");
            redraw();
        }));
        gaAnim.setCycleCount(history.size());
        gaAnim.setOnFinished(e -> {
            GenerationRecord last = history.get(history.size() - 1);
            status.setText(String.format(Locale.US,
                    "Finished at generation %d: q1=%.4f deg, q2=%.4f deg, end-effector (%.5f, %.5f), error=%.6f %s",
                    last.generation(), Math.toDegrees(last.q1()), Math.toDegrees(last.q2()),
                    last.x(), last.y(), last.error(), last.error() < 0.01 ? "(error < 0.01 OK)" : "(error >= 0.01)"));
            updateMatrixText();
        });
        gaAnim.play();
    }

    // =====================================================================
    // Helpers
    // =====================================================================

    /** Read a1, a2 from the text fields and rebuild the arm. */
    private boolean readArm() {
        try {
            double a1 = Double.parseDouble(a1Field.getText().trim());
            double a2 = Double.parseDouble(a2Field.getText().trim());
            if (a1 <= 0 || a2 <= 0) {
                status.setText("Arm lengths must be greater than 0.");
                return false;
            }
            arm = new RobotArm2D(a1, a2);
            return true;
        } catch (NumberFormatException ex) {
            status.setText("Please enter valid numbers for a1 and a2.");
            return false;
        }
    }

    private void stopAnimations() {
        if (poseAnim != null) poseAnim.stop();
        if (gaAnim != null) gaAnim.stop();
    }

    /** Show the matrices and positions for the current pose. */
    private void updateMatrixText() {
        double[][] tBA = arm.transformBA(q1);
        double[][] tCB = arm.transformCB(q2);
        double[][] tCA = arm.transformCA(q1, q2);
        double[] j2 = arm.jointPosition(q1);
        double[] ee = arm.endEffector(q1, q2);
        matrixArea.setText(String.format(Locale.US,
                "q1 = %.3f deg, q2 = %.3f deg%n%n"
                + "T_B^A = Rot(q1) * Trans(a1,0)%n%s%n"
                + "T_C^B = Rot(q2) * Trans(a2,0)%n%s%n"
                + "T_C^A = T_B^A * T_C^B%n%s%n"
                + "Joint 2 position   : (%.5f, %.5f)%n"
                + "End-effector (x, y): (%.5f, %.5f)%n",
                Math.toDegrees(q1), Math.toDegrees(q2),
                RobotArm2D.matrixToString(tBA), RobotArm2D.matrixToString(tCB),
                RobotArm2D.matrixToString(tCA), j2[0], j2[1], ee[0], ee[1]));
    }

    private static TextArea monoArea(int size) {
        TextArea ta = new TextArea();
        ta.setEditable(false);
        ta.setFont(Font.font("Monospaced", size - 2));
        return ta;
    }

    // =====================================================================
    // Drawing
    // =====================================================================
    private void redraw() {
        GraphicsContext g = canvas.getGraphicsContext2D();
        double w = canvas.getWidth(), h = canvas.getHeight();
        g.setFill(Color.WHITE);
        g.fillRect(0, 0, w, h);

        double reach = arm.getA1() + arm.getA2();
        double scale = Math.min(w, h) / 2.0 * 0.85 / reach;   // pixels per unit
        double cx = w / 2, cy = h / 2;                         // base joint at the centre

        // axes
        g.setStroke(Color.LIGHTGRAY);
        g.setLineWidth(1);
        g.strokeLine(0, cy, w, cy);
        g.strokeLine(cx, 0, cx, h);

        // reachable area (outer and inner circle)
        g.setStroke(Color.web("#bbbbbb"));
        g.setLineDashes(6, 6);
        double ro = reach * scale;
        g.strokeOval(cx - ro, cy - ro, 2 * ro, 2 * ro);
        double ri = Math.abs(arm.getA1() - arm.getA2()) * scale;
        if (ri > 1) g.strokeOval(cx - ri, cy - ri, 2 * ri, 2 * ri);
        g.setLineDashes(null);

        // target marker
        if (target != null) {
            double tx = cx + target[0] * scale, ty = cy - target[1] * scale;
            g.setStroke(Color.RED);
            g.setLineWidth(2);
            g.strokeLine(tx - 9, ty - 9, tx + 9, ty + 9);
            g.strokeLine(tx - 9, ty + 9, tx + 9, ty - 9);
            g.setFill(Color.RED);
            g.fillText(String.format(Locale.US, "target (%.2f, %.2f)", target[0], target[1]), tx + 12, ty - 8);
        }

        // arm (positions come from the forward kinematics in RobotArm2D)
        double[] j2 = arm.jointPosition(q1);
        double[] ee = arm.endEffector(q1, q2);
        double x1 = cx + j2[0] * scale, y1 = cy - j2[1] * scale;
        double x2 = cx + ee[0] * scale, y2 = cy - ee[1] * scale;

        g.setLineWidth(14);
        g.setStroke(Color.web("#e8a0a0"));            // link 1 (pink, like the figure)
        g.strokeLine(cx, cy, x1, y1);
        g.setStroke(Color.web("#9a9ad0"));            // link 2 (purple)
        g.strokeLine(x1, y1, x2, y2);

        g.setFill(Color.BLACK);                        // joints
        g.fillOval(cx - 7, cy - 7, 14, 14);
        g.fillOval(x1 - 7, y1 - 7, 14, 14);
        g.setFill(Color.web("#2a9d2a"));               // end-effector
        g.fillOval(x2 - 7, y2 - 7, 14, 14);

        // labels
        g.setFill(Color.BLACK);
        g.fillText("{A} base (q1)", cx + 10, cy + 22);
        g.fillText("{B} joint 2 (q2)", x1 + 10, y1 + 22);
        g.fillText(String.format(Locale.US, "{C} end-effector (%.3f, %.3f)", ee[0], ee[1]), x2 + 10, y2 - 10);
    }

    public static void main(String[] args) {
        launch(args);
    }
}
