package org.firstinspires.ftc.teamcode.DriveCode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Axon Turret Test", group = "Test")

public class AxonTurretTest extends LinearOpMode {

    private enum Mode {
        MANUAL,
        HOLD_ANGLE
    }

    private boolean returningToZero = false;

    // Hardware
    private static final String SERVO_NAME = "servo";
    private static final String ENCODER_NAME = "encoder";

    // Mechanical Stuff
    private static final double GEAR_RATIO = 1.0;

    private static final boolean SERVO_REVERSED = false;
    private static final boolean ENCODER_REVERSED = true;

    // Software limits in degrees.
    private static final double MIN_ANGLE = -140.0;
    private static final double MAX_ANGLE = 140.0;

    // !! CONTROLLER TUNING !!
    private static final double KP = 0.008;
    private static final double KD = 0.0008;
    private static final double KS = 0.02;
    private static final double KS_TAPER_DEG = 10.0;
    private static final double TOLERANCE_DEG = 2.0;
    private static final double MAX_POWER = 1.0;

    // Manual mode
    private static final double MANUAL_POWER = 0.3;
    // If true, manual mode won't push the turret past MIN_ANGLE / MAX_ANGLE.
    private static final boolean MANUAL_RESPECT_LIMITS = true;

    private static final double STEP_FINE = 1.0;
    private static final double STEP_COARSE = 10.0;

    private CRServo servo;
    private AnalogInput encoder;

    private Mode mode = Mode.HOLD_ANGLE;

    // Angle tracking
    private double lastRawServoDeg;
    private double totalServoDeg = 0.0;
    private double zeroOffsetServoDeg = 0.0;

    private long lastTimeNanos = System.nanoTime();
    private double velocityDegPerSec = 0.0;
    private double lastTurretDeg = 0.0;

    private double targetTurretDeg = 0.0;

    // Gamepad edge detection
    private boolean prevUp, prevDown, prevLeft, prevRight, prevA, prevB, prevY, prevX, prevBack;

    @Override
    public void runOpMode() {
        servo = hardwareMap.get(CRServo.class, SERVO_NAME);
        encoder = hardwareMap.get(AnalogInput.class, ENCODER_NAME);
        servo.setDirection(SERVO_REVERSED ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);

        // Whatever position the turret is in at init counts as 0 degrees.
        lastRawServoDeg = readRawServoDegrees();
        totalServoDeg = 0.0;

        telemetry.addLine("Turret zeroed at current position.");
        telemetry.addLine("Back: toggle MANUAL / HOLD_ANGLE");
        telemetry.addLine("MANUAL: bumpers drive the turret");
        telemetry.addLine("HOLD_ANGLE: DPad U/D: +/-" + STEP_COARSE + "  L/R: -/+" + STEP_FINE);
        telemetry.addLine("A: 0   B: 90   Y: -90   X: re-zero here");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            updateAngleTracking();
            handleGamepadInput();

            double currentDeg = getTurretAngleDeg();
            double output;

            if (mode == Mode.MANUAL) {
                if (gamepad1.left_bumper || gamepad1.right_bumper) {
                    returningToZero = false;
                }

                if (returningToZero) {
                    targetTurretDeg = 0.0;
                    double error = targetTurretDeg - currentDeg;
                    output = computePower(error);
                    if (Math.abs(error) < TOLERANCE_DEG && Math.abs(velocityDegPerSec) < 15.0) {
                        returningToZero = false;
                    }
                } else {
                    output = computeManualPower(currentDeg);
                    targetTurretDeg = Range.clip(currentDeg, MIN_ANGLE, MAX_ANGLE);
                }
            } else {
                output = computePower(targetTurretDeg - currentDeg);
            }

            servo.setPower(output);

            telemetry.addData("Mode", mode);
            telemetry.addData("Returning to 0", returningToZero);
            telemetry.addData("Target (deg)", "%.1f", targetTurretDeg);
            telemetry.addData("Current (deg)", "%.1f", currentDeg);
            telemetry.addData("Error (deg)", "%.1f", targetTurretDeg - currentDeg);
            telemetry.addData("Power", "%.3f", output);
            telemetry.addData("Raw servo angle (0-360)", "%.1f", lastRawServoDeg);
            telemetry.addData("Feedback voltage", "%.3f V", encoder.getVoltage());
            telemetry.addData("Velocity (deg/s)", "%.1f", velocityDegPerSec);
            telemetry.update();
        }

        servo.setPower(0);
    }

    // Angle Sensing

    /** Servo shaft angle 0-360 from the analog feedback wire. */
    private double readRawServoDegrees() {
        double deg = encoder.getVoltage() / encoder.getMaxVoltage() * 360.0;
        return ENCODER_REVERSED ? (360.0 - deg) % 360.0 : deg;
    }

    /** Unwraps the 0-360 reading. */
    private void updateAngleTracking() {
        double raw = readRawServoDegrees();
        double delta = raw - lastRawServoDeg;
        if (delta > 180.0) {
            delta -= 360.0;
        } else if (delta < -180.0) {
            delta += 360.0;
        }
        totalServoDeg += delta;
        lastRawServoDeg = raw;

        // Velocity estimate
        long now = System.nanoTime();
        double dt = (now - lastTimeNanos) / 1e9;
        lastTimeNanos = now;
        double turretDeg = getTurretAngleDeg();
        if (dt > 0.0) {
            double instVel = (turretDeg - lastTurretDeg) / dt;
            velocityDegPerSec = 0.7 * velocityDegPerSec + 0.3 * instVel;
        }
        lastTurretDeg = turretDeg;
    }

    /** Turret angle in degrees, relative to the zero point. */
    private double getTurretAngleDeg() {
        return (totalServoDeg - zeroOffsetServoDeg) / GEAR_RATIO;
    }

    // Control

    private double computePower(double errorDeg) {
        // Inside tolerance AND slow: hold still
        if (Math.abs(errorDeg) < TOLERANCE_DEG && Math.abs(velocityDegPerSec) < 15.0) {
            return 0.0;
        }
        // Fade friction compensation out as we approach the target
        double ksScale = Math.min(1.0, Math.abs(errorDeg) / KS_TAPER_DEG);
        double power = KP * errorDeg
                + KS * ksScale * Math.signum(errorDeg)
                - KD * velocityDegPerSec;
        return Range.clip(power, -MAX_POWER, MAX_POWER);
    }

    private double computeManualPower(double currentDeg) {
        double power = 0.0;
        if (gamepad1.right_bumper) {
            power += MANUAL_POWER;
        }
        if (gamepad1.left_bumper) {
            power -= MANUAL_POWER;
        }

        if (MANUAL_RESPECT_LIMITS) {
            if (power > 0.0 && currentDeg >= MAX_ANGLE) {
                power = 0.0;
            } else if (power < 0.0 && currentDeg <= MIN_ANGLE) {
                power = 0.0;
            }
        }
        return power;
    }

    // Input

    private void setTarget(double deg) {
        targetTurretDeg = Range.clip(deg, MIN_ANGLE, MAX_ANGLE);
    }

    private void toggleMode() {
        if (mode == Mode.MANUAL) {
            mode = Mode.HOLD_ANGLE;
        } else {
            mode = Mode.MANUAL;
        }
        returningToZero = false;
        setTarget(getTurretAngleDeg());
    }

    private void handleGamepadInput() {
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;
        boolean a = gamepad1.a;
        boolean b = gamepad1.b;
        boolean y = gamepad1.y;
        boolean x = gamepad1.x;
        boolean back = gamepad1.back;

        if (back && !prevBack) toggleMode();

        // Target changes only apply in HOLD_ANGLE; manual mode keeps the target glued to the turret.
        if (mode == Mode.HOLD_ANGLE) {
            if (up && !prevUp) setTarget(targetTurretDeg + STEP_COARSE);
            if (down && !prevDown) setTarget(targetTurretDeg - STEP_COARSE);
            if (right && !prevRight) setTarget(targetTurretDeg + STEP_FINE);
            if (left && !prevLeft) setTarget(targetTurretDeg - STEP_FINE);
            if (b && !prevB) setTarget(90.0);
            if (y && !prevY) setTarget(-90.0);
        }

        if (a && !prevA) {
            if (mode == Mode.HOLD_ANGLE) {
                setTarget(0.0);
            } else {
                returningToZero = true;
            }
        }

        if (x && !prevX) {
            zeroOffsetServoDeg = totalServoDeg;
            targetTurretDeg = 0.0;
        }

        prevUp = up;
        prevDown = down;
        prevLeft = left;
        prevRight = right;
        prevA = a;
        prevB = b;
        prevY = y;
        prevX = x;
        prevBack = back;
    }
}