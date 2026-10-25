package org.firstinspires.ftc.teamcode.DriveCode.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Turret {

    public enum Mode {
        MANUAL,
        HOLD_ANGLE
    }

    //Hardware
    public static final String DEFAULT_SERVO_NAME = "servo";
    public static final String DEFAULT_ENCODER_NAME = "encoder";

    //Mechanical shtuff
    public static double GEAR_RATIO = 1.0;
    public static boolean SERVO_REVERSED = false;
    public static boolean ENCODER_REVERSED = true;

    public static double MIN_ANGLE = -140.0;
    public static double MAX_ANGLE = 140.0;

    //Controller tuning
    public static double KP = 0.008;
    public static double KD = 0.0008;
    public static double KS = 0.02;
    public static double KS_TAPER_DEG = 10.0;
    public static double TOLERANCE_DEG = 2.0;
    public static double SETTLE_VELOCITY_DEG_PER_SEC = 15.0;
    public static double MAX_POWER = 0.3;

    //Manual mode
    public static double MANUAL_POWER = 0.3;
    public static double MANUAL_DEADBAND = 0.05;
    public static double MANUAL_MIN_ANGLE = -110.0;
    public static double MANUAL_MAX_ANGLE = 110.0;
    public static boolean MANUAL_RESPECT_LIMITS = true;

    private final CRServo servo;
    private final AnalogInput encoder;

    private Mode mode = Mode.HOLD_ANGLE;
    private double targetDeg = 0.0;
    private double manualInput = 0.0;
    private boolean returningToZero = false;
    private double lastOutput = 0.0;

    // Angle tracking
    private double lastRawServoDeg;
    private double totalServoDeg = 0.0;
    private double zeroOffsetServoDeg = 0.0;

    private long lastTimeNanos = System.nanoTime();
    private double velocityDegPerSec = 0.0;
    private double lastTurretDeg = 0.0;

    public Turret(HardwareMap hardwareMap) {
        this(hardwareMap, DEFAULT_SERVO_NAME, DEFAULT_ENCODER_NAME);
    }

    public Turret(HardwareMap hardwareMap, String servoName, String encoderName) {
        servo = hardwareMap.get(CRServo.class, servoName);
        encoder = hardwareMap.get(AnalogInput.class, encoderName);
        servo.setDirection(SERVO_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        lastRawServoDeg = readRawServoDegrees();
        totalServoDeg = 0.0;
    }

    //Main loop
    public void update() {
        updateAngleTracking();
        double currentDeg = getAngle();
        double output;

        if (mode == Mode.MANUAL) {
            if (Math.abs(manualInput) > MANUAL_DEADBAND) {
                returningToZero = false;
            }

            if (returningToZero) {
                targetDeg = 0.0;
                output = computePower(targetDeg - currentDeg);
                if (atTarget()) {
                    returningToZero = false;
                }
            } else {
                output = computeManualPower(currentDeg);
                targetDeg = Range.clip(currentDeg, MIN_ANGLE, MAX_ANGLE);
            }
        } else {
            output = computePower(targetDeg - currentDeg);
        }

        lastOutput = output;
        servo.setPower(output);
    }

    public void stop() {
        lastOutput = 0.0;
        servo.setPower(0.0);
    }

    //Commands
    public void setMode(Mode newMode) {
        if (newMode == mode) {
            return;
        }
        mode = newMode;
        returningToZero = false;
        targetDeg = Range.clip(getAngle(), MIN_ANGLE, MAX_ANGLE);
    }

    public void toggleMode() {
        setMode(mode == Mode.MANUAL ? Mode.HOLD_ANGLE : Mode.MANUAL);
    }

    public void setTargetAngle(double deg) {
        targetDeg = Range.clip(deg, MIN_ANGLE, MAX_ANGLE);
    }

    public void adjustTargetAngle(double deltaDeg) {
        setTargetAngle(targetDeg + deltaDeg);
    }

    public void setManualInput(double input) {
        manualInput = Range.clip(input, -1.0, 1.0);
    }

    public void returnToZero() {
        if (mode == Mode.HOLD_ANGLE) {
            setTargetAngle(0.0);
        } else {
            returningToZero = true;
        }
    }

    public void zero() {
        zeroOffsetServoDeg = totalServoDeg;
        targetDeg = 0.0;
        returningToZero = false;
        lastTurretDeg = 0.0;
        velocityDegPerSec = 0.0;
    }

    public String returnBlank() {
        return "";
    }

    //State
    public Mode getMode() {
        return mode;
    }

    public double getAngle() {
        return (totalServoDeg - zeroOffsetServoDeg) / GEAR_RATIO;
    }

    public double getTargetAngle() {
        return targetDeg;
    }

    public double getError() {
        return targetDeg - getAngle();
    }

    public double getVelocity() {
        return velocityDegPerSec;
    }

    public double getLastOutput() {
        return lastOutput;
    }

    public boolean isReturningToZero() {
        return returningToZero;
    }

    public boolean atTarget() {
        return Math.abs(getError()) < TOLERANCE_DEG
                && Math.abs(velocityDegPerSec) < SETTLE_VELOCITY_DEG_PER_SEC;
    }

    public double getRawServoAngle() {
        return lastRawServoDeg;
    }

    public double getFeedbackVoltage() {
        return encoder.getVoltage();
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("TURRET DATA", returnBlank());
        telemetry.addData("Turret mode", mode);
        telemetry.addData("Turret returning to 0", returningToZero);
        telemetry.addData("Turret target (deg)", "%.1f", targetDeg);
        telemetry.addData("Turret current (deg)", "%.1f", getAngle());
        telemetry.addData("Turret error (deg)", "%.1f", getError());
        telemetry.addData("Turret power", "%.3f", lastOutput);
        telemetry.addData("Turret raw servo angle", "%.1f", lastRawServoDeg);
        telemetry.addData("Turret feedback voltage", "%.3f V", encoder.getVoltage());
        telemetry.addData("Turret velocity (deg/s)", "%.1f", velocityDegPerSec);
    }

    //Angle sensing
    private double readRawServoDegrees() {
        double deg = encoder.getVoltage() / encoder.getMaxVoltage() * 360.0;
        return ENCODER_REVERSED ? (360.0 - deg) % 360.0 : deg;
    }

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

        long now = System.nanoTime();
        double dt = (now - lastTimeNanos) / 1e9;
        lastTimeNanos = now;
        double turretDeg = getAngle();
        if (dt > 0.0) {
            double instVel = (turretDeg - lastTurretDeg) / dt;
            velocityDegPerSec = 0.7 * velocityDegPerSec + 0.3 * instVel;
        }
        lastTurretDeg = turretDeg;
    }

    //Control
    private double computePower(double errorDeg) {
        if (Math.abs(errorDeg) < TOLERANCE_DEG
                && Math.abs(velocityDegPerSec) < SETTLE_VELOCITY_DEG_PER_SEC) {
            return 0.0;
        }
        double ksScale = Math.min(1.0, Math.abs(errorDeg) / KS_TAPER_DEG);
        double power = KP * errorDeg
                + KS * ksScale * Math.signum(errorDeg)
                - KD * velocityDegPerSec;
        return Range.clip(power, -MAX_POWER, MAX_POWER);
    }

    private double computeManualPower(double currentDeg) {
        double power = Math.abs(manualInput) > MANUAL_DEADBAND ? manualInput * MANUAL_POWER : 0.0;

        if (MANUAL_RESPECT_LIMITS) {
            if (power > 0.0 && currentDeg >= MANUAL_MAX_ANGLE) {
                power = 0.0;
            } else if (power < 0.0 && currentDeg <= MANUAL_MIN_ANGLE) {
                power = 0.0;
            }
        }
        return power;
    }
}