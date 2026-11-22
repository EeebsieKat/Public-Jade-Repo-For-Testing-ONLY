package org.firstinspires.ftc.teamcode.DriveCode.subsystems;

import android.graphics.Color;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Shooter;

@Config
public class NectarShotAssist {

    public enum Piece { NONE, POLLEN, NECTAR }

    //----Color Thresholds---///
    public static double POLLEN_HUE_MIN = 35;
    public static double POLLEN_HUE_MAX = 75;
    public static double NECTAR_HUE_MIN = 180;
    public static double NECTAR_HUE_MAX = 300;
    public static double MIN_SATURATION = 0.35;
    public static double MIN_VALUE = 0.08;
    public static double MAX_DISTANCE_CM = 5.0;
    public static float GAIN = 4.0f;

    //----Nectar Brake Tuning---///
    public static double NECTAR_DELAY_MS = 0;
    public static double NECTAR_HOLD_MS = 150;
    public static double NECTAR_VELOCITY = 0;
    public static boolean ENABLED = true;

    //----Hardware---///
    private final NormalizedColorSensor colorSensor;
    private final DistanceSensor distanceSensor;
    private final Shooter shooter;

    //----State---///
    private final ElapsedTime nectarTimer = new ElapsedTime();
    private boolean nectarPending = false;
    private Piece lastPiece = Piece.NONE;
    private Piece currentPiece = Piece.NONE;

    private float hue, sat, val;
    private double distanceCm = Double.NaN;
    private final float[] hsv = new float[3];

    public NectarShotAssist(HardwareMap hardwareMap, Shooter shooter, String sensorName) {
        this.shooter = shooter;
        colorSensor = hardwareMap.get(NormalizedColorSensor.class, sensorName);
        colorSensor.setGain(GAIN);
        distanceSensor = (colorSensor instanceof DistanceSensor) ? (DistanceSensor) colorSensor : null;
    }//NectarShotAssist

    //----Update---///
    public void update() {
        readSensor();
        currentPiece = classify();

        if (ENABLED && currentPiece == Piece.NECTAR && lastPiece != Piece.NECTAR && shooterIsOn()) {
            nectarPending = true;
            nectarTimer.reset();
        }
        lastPiece = currentPiece;

        if (nectarPending) {
            double t = nectarTimer.milliseconds();
            if (t >= NECTAR_DELAY_MS + NECTAR_HOLD_MS || !shooterIsOn()) {
                nectarPending = false;
            } else if (t >= NECTAR_DELAY_MS) {
                shooter.setVelocity(NECTAR_VELOCITY);
            }
        }
    }//update

    //----Sensor---///
    private static boolean shooterIsOn() {
        return Shooter.power > 0;
    }//shooterIsOn

    private void readSensor() {
        NormalizedRGBA rgba = colorSensor.getNormalizedColors();
        Color.colorToHSV(rgba.toColor(), hsv);
        hue = hsv[0];
        sat = hsv[1];
        val = hsv[2];
        if (distanceSensor != null) {
            distanceCm = distanceSensor.getDistance(DistanceUnit.CM);
        }
    }//readSensor

    private Piece classify() {
        if (distanceSensor != null && !Double.isNaN(distanceCm) && distanceCm > MAX_DISTANCE_CM) return Piece.NONE;
        if (sat < MIN_SATURATION || val < MIN_VALUE) return Piece.NONE;
        if (inHueBand(hue, NECTAR_HUE_MIN, NECTAR_HUE_MAX)) return Piece.NECTAR;
        if (inHueBand(hue, POLLEN_HUE_MIN, POLLEN_HUE_MAX)) return Piece.POLLEN;
        return Piece.NONE;
    }//classify

    private static boolean inHueBand(double h, double min, double max) {
        return (min <= max) ? (h >= min && h <= max) : (h >= min || h <= max);
    }//inHueBand

    //----Accessors---///
    public Piece getPiece() {
        return currentPiece;
    }//getPiece

    public boolean isBrakingForNectar() {
        return nectarPending && nectarTimer.milliseconds() >= NECTAR_DELAY_MS;
    }//isBrakingForNectar

    //----Telemetry---///
    public void display_telemetry(Telemetry telemetry) {
        telemetry.addData("Piece seen", currentPiece);
        telemetry.addData("Nectar brake active", isBrakingForNectar());
        telemetry.addData("Color HSV", "H %.0f  S %.2f  V %.2f", hue, sat, val);
        if (distanceSensor != null) {
            telemetry.addData("Color distance (cm)", "%.1f", distanceCm);
        }
    }//display_telemetry
}//NectarShotAssist
