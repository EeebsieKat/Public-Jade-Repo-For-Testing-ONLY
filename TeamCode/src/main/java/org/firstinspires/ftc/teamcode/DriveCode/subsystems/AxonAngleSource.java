package org.firstinspires.ftc.teamcode.DriveCode.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;

// Turns an Axon feedback wire (0-3.3 V per servo revolution) into a continuous turret angle.
public class AxonAngleSource implements OldTurret.AngleSource {

    public static double GEAR_RATIO = 1.0;  // servo revolutions per turret revolution
    public static double DIRECTION = -1.0;   // flip to -1.0 if the angle counts the wrong way vs. the turret angle
    public static double MAX_VOLTAGE = 3.3;

    // Survives OpMode switches (Auto -> TeleOp), lost if the robot app restarts
    private static boolean hasSaved = false;
    private static double savedUnwrappedRad = 0.0;
    private static double savedLastRawRad = 0.0;

    private final AnalogInput input;
    private double lastRawRad;
    private double unwrappedRad;

    public AxonAngleSource(AnalogInput input) {
        this.input = input;
        if (hasSaved) {
            lastRawRad = savedLastRawRad;
            unwrappedRad = savedUnwrappedRad;
        } else {
            lastRawRad = readRawRad();
            unwrappedRad = 0.0;
            save();
        }
    }

    // Call while the turret is physically centered
    public void zero() {
        lastRawRad = readRawRad();
        unwrappedRad = 0.0;
        save();
    }

    public double getVoltage() {
        return input.getVoltage();
    }

    @Override
    public double getAngleRads() {
        double raw = readRawRad();
        double delta = raw - lastRawRad;

        // The reading jumped across the 0/360 seam, so unwrap it
        if (delta > Math.PI) delta -= 2 * Math.PI;
        if (delta < -Math.PI) delta += 2 * Math.PI;

        unwrappedRad += delta;
        lastRawRad = raw;
        save();

        return DIRECTION * unwrappedRad / GEAR_RATIO;
    }

    private double readRawRad() {
        return input.getVoltage() / MAX_VOLTAGE * 2 * Math.PI;
    }

    private void save() {
        hasSaved = true;
        savedUnwrappedRad = unwrappedRad;
        savedLastRawRad = lastRawRad;
    }

    /** Fold the unwrapped angle back into (-180, 180] after multi-turn motion. Follow with turret.freeze(). */
    public void rebase() {
        unwrappedRad = Math.atan2(Math.sin(unwrappedRad), Math.cos(unwrappedRad));
        lastRawRad = readRawRad();
        save();
    }
}