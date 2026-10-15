package org.firstinspires.ftc.teamcode.DriveCode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.DriveCode.subsystems.AxonAngleSource;

/**
 * STEP 1 (direction check, no closed loop): hold RIGHT TRIGGER. Measured angle
 *         should INCREASE. If it decreases, flip AxonAngleSource.DIRECTION.
 *         LEFT TRIGGER spins the other way.
 * STEP 2 (closed loop): press a button to pick a target.
 *   A = 0   B = 90   X = -90   Y = 180
 *   D-pad up/down = +/-15   D-pad left/right = +/-5
 *   Left bumper  = re-zero (turret must be physically centered)
 *   Right bumper = stop
 * STEP 3 (sweep): press BACK to start/stop an automatic loop through
 *   SWEEP_WAYPOINTS, pausing DWELL_SEC at each one. Any trigger, target
 *   button, or the right bumper cancels the sweep.
 * Starts STOPPED. Nothing moves until you press a trigger, target button, or Back.
 */
@TeleOp(name = "Turret Rotation Test", group = "Test")
public class TurretRotationTest extends LinearOpMode {

    private static final String SERVO_NAME = "servo";
    private static final String ENCODER_NAME = "encoder";
    private static final boolean INVERT_SERVO = false;

    private static final double KP = 0.015;
    private static final double MIN_POWER = 0.04;      // set just above the lowest power that actually moves it
    private static final double MAX_POWER = 0.30;
    private static final double MANUAL_POWER = 0.15;
    private static final double TOLERANCE_DEG = 3.0;   // stop when within this
    private static final double REENGAGE_DEG = 6.0;    // only start moving again past this
    private static final double LIMIT_DEG = 180.0;
    private static final double RUNAWAY_DEG = 270.0;   // past this, cut power

    // Sweep settings. For a bare 180 <-> -180 loop, use { 180.0, -180.0 }
    private static final double[] SWEEP_WAYPOINTS = { 180.0, 90.0, 0.0, -90.0, -180.0, -90.0, 0.0, 90.0 };
    private static final double DWELL_SEC = 3.0;       // pause at each waypoint

    private CRServo servo;
    private AxonAngleSource angleSource;
    private final ElapsedTime dwellTimer = new ElapsedTime();

    private double targetDeg = 0.0;
    private boolean stopped = true;
    private boolean runaway = false;
    private boolean manualActive = false;
    private boolean arrived = false;

    private boolean sweepActive = false;
    private boolean dwelling = false;
    private int sweepIndex = 0;

    private boolean prevA, prevB, prevX, prevY;
    private boolean prevUp, prevDown, prevLeft, prevRight;
    private boolean prevLb, prevRb, prevBack;

    @Override
    public void runOpMode() {
        servo = hardwareMap.get(CRServo.class, SERVO_NAME);
        servo.setDirection(INVERT_SERVO ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);
        servo.setPower(0);

        AnalogInput input = hardwareMap.get(AnalogInput.class, ENCODER_NAME);
        angleSource = new AxonAngleSource(input);

        // Wipe any stale saved angle from a previous OpMode
        angleSource.zero();

        telemetry.addLine("Center the turret, then press START.");
        telemetry.addLine("Starts stopped. Triggers = manual, buttons = targets, Back = sweep.");
        telemetry.update();

        waitForStart();
        angleSource.zero(); // re-zero at start in case it was nudged during init

        while (opModeIsActive()) {
            double currentDeg = Math.toDegrees(angleSource.getAngleRads());

            handleInput();

            if (Math.abs(currentDeg) > RUNAWAY_DEG) {
                runaway = true;
                stopped = true;
                sweepActive = false;
            }

            updateSweep();

            double power = chooseOutput(currentDeg);
            servo.setPower(power);

            double errorDeg = targetDeg - currentDeg;
            telemetry.addData("Mode", manualActive ? "MANUAL" : (stopped ? "STOPPED" : "AUTO"));
            telemetry.addData("Sweep", sweepActive
                    ? ("ON, waypoint " + (sweepIndex + 1) + "/" + SWEEP_WAYPOINTS.length)
                    : "OFF");
            if (sweepActive && dwelling) {
                telemetry.addData("Dwell remaining (s)", "%.1f",
                        Math.max(0.0, DWELL_SEC - dwellTimer.seconds()));
            }
            telemetry.addData("Runaway guard tripped", runaway);
            telemetry.addData("Arrived", arrived);
            telemetry.addData("Target (deg)", "%.1f", targetDeg);
            telemetry.addData("Measured (deg)", "%.1f", currentDeg);
            telemetry.addData("Error (deg)", "%.1f", errorDeg);
            telemetry.addData("Power", "%.2f", power);
            telemetry.addData("Raw voltage", "%.3f V", angleSource.getVoltage());
            telemetry.update();
        }

        servo.setPower(0);
    }

    private void updateSweep() {
        if (!sweepActive) return;

        if (arrived) {
            if (!dwelling) {
                dwelling = true;
                dwellTimer.reset();
            } else if (dwellTimer.seconds() >= DWELL_SEC) {
                sweepIndex = (sweepIndex + 1) % SWEEP_WAYPOINTS.length;
                applyTarget(SWEEP_WAYPOINTS[sweepIndex]);
            }
        }
    }

    private double chooseOutput(double currentDeg) {
        double rt = gamepad1.right_trigger;
        double lt = gamepad1.left_trigger;

        // Manual open-loop mode for checking direction
        manualActive = (rt > 0.05 || lt > 0.05);
        if (manualActive) {
            stopped = true; // closed loop stays off until a target is picked
            sweepActive = false;
            return MANUAL_POWER * (rt - lt);
        }

        if (stopped) return 0.0;

        double errorDeg = targetDeg - currentDeg;
        double absError = Math.abs(errorDeg);

        // Hysteresis: once arrived, stay off until the error grows past REENGAGE_DEG
        if (arrived) {
            if (absError < REENGAGE_DEG) return 0.0;
            arrived = false;
            dwelling = false;
        }

        if (absError <= TOLERANCE_DEG) {
            arrived = true;
            return 0.0;
        }

        double magnitude = Math.abs(KP * errorDeg);
        magnitude = Math.max(MIN_POWER, Math.min(MAX_POWER, magnitude));
        return Math.signum(errorDeg) * magnitude;
    }

    // Used by the sweep itself, does not cancel the sweep
    private void applyTarget(double deg) {
        targetDeg = Math.max(-LIMIT_DEG, Math.min(LIMIT_DEG, deg));
        stopped = false;
        runaway = false;
        arrived = false;
        dwelling = false;
    }

    // Used by manual button presses, cancels the sweep
    private void setTarget(double deg) {
        sweepActive = false;
        applyTarget(deg);
    }

    private void startSweep() {
        sweepActive = true;
        sweepIndex = 0;
        applyTarget(SWEEP_WAYPOINTS[sweepIndex]);
    }

    private void stopSweep() {
        sweepActive = false;
        stopped = true;
        dwelling = false;
    }

    private void handleInput() {
        boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
        boolean lb = gamepad1.left_bumper, rb = gamepad1.right_bumper;
        boolean back = gamepad1.back;

        if (a && !prevA) setTarget(0.0);
        if (b && !prevB) setTarget(90.0);
        if (x && !prevX) setTarget(-90.0);
        if (y && !prevY) setTarget(180.0);

        if (up && !prevUp) setTarget(targetDeg + 15.0);
        if (down && !prevDown) setTarget(targetDeg - 15.0);
        if (right && !prevRight) setTarget(targetDeg + 5.0);
        if (left && !prevLeft) setTarget(targetDeg - 5.0);

        if (back && !prevBack) {
            if (sweepActive) stopSweep();
            else startSweep();
        }

        if (lb && !prevLb) {
            angleSource.zero();
            targetDeg = 0.0;
            stopped = true;
            runaway = false;
            arrived = false;
            sweepActive = false;
            dwelling = false;
        }
        if (rb && !prevRb) {
            stopped = true;
            sweepActive = false;
            dwelling = false;
        }

        prevA = a; prevB = b; prevX = x; prevY = y;
        prevUp = up; prevDown = down; prevLeft = left; prevRight = right;
        prevLb = lb; prevRb = rb; prevBack = back;
    }
}