package org.firstinspires.ftc.teamcode.DriveCode.subsystems;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.MecanumDrive;

public class OldTurret {

    // MODE
    public enum Mode {MANUAL, HOLD_ANGLE, TRACK}

    public interface AngleSource {
        double getAngleRads();
    }

    // FTC DASHBOARD VARIABLES - just random values for now, we need to tune these!
    public static double GEAR_RATIO = 1.0;
    public static double MIN_ANGLE_RAD = Math.toRadians(-150);
    public static double MAX_ANGLE_RAD = Math.toRadians(150);

    // SERVO DRIVE
    public static double SERVO_MAX_RAD_PER_S = 5.0; // servo speed at power 1.0
    public static double POWER_SIGN = 1.0; // flip to -1.0 if the turret turns the wrong way
    public static double KP = 2.0; // power per radian of error
    public static double MAX_POWER = 1.0;
    public static double MIN_POWER = 0.05;
    public static double POWER_DEADBAND_RAD = Math.toRadians(1.0);

    public static double MAX_SLEW_RAD_PER_S = 4.0;
    public static double MANUAL_RATE_RAD_PER_S = 2.0;

    // VISION - also tune these?
    public static boolean CAMERA_ON_TURRET = true;
    public static double CAMERA_YAW_OFFSET_RAD = 0.0;
    public static double TRACK_GAIN = 0.7;
    public static double TX_DEADBAND_RAD = Math.toRadians(1.0);
    public static double AIM_OFFSET_RAD = 0.0;
    public static double TX_SIGN = -1.0;
    public static double MAX_STALENESS_MS = 60;
    public static double LOST_TARGET_TIMEOUT_S = 0.3;
    public static double LOCKED_ON_TOLERANCE_RAD = Math.toRadians(3.0);

    public static double TIPPED_PITCH_DELTA_RAD = Math.toRadians(15); // <- dunno but I added it

    // HIVE STUFF
    public static class Cell {
        public final int[] tagIds;
        public final double x, y;

        public Cell(int[] tagIds, double x, double y) {
            this.tagIds = tagIds;
            this.x = x;
            this.y = y;
        }

        public boolean owns(int id) {
            for (int t : tagIds) if (t == id) return true;
            return false;
        }
    }

    // TODO verify every ID against Figure 9-17 or the Limelight tag view. -1 never matches anything.
    // TODO fill in x/y from the field CAD / Figure 9-8 (cells are ~18.8 in apart along the hive axis).
    private final Cell[] redCells = {
            new Cell(new int[]{0, 1, 2, 3}, 0, 0),
            new Cell(new int[]{4, 5, 6, 7}, 0, 0)
    };
    private final Cell[] blueCells = {
            new Cell(new int[]{-1, -1, -1, -1}, 0, 0), // not sure about this one
            new Cell(new int[]{38, 39, 40, 41}, 0, 0)
    };

    // HARDWARE
    private final CRServo servo;
    private final Limelight3A limelight;
    private AngleSource angleSource = null;

    public OldTurret(CRServo servo, Limelight3A limelight) {
        this.servo = servo;
        this.limelight = limelight;
    }

    // PRIVATE VARS
    private final ElapsedTime sinceLastSeen = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double commandedAngleRads = 0.0;
    private double estimatedAngleRads = 0.0;
    private double lastPower = 0.0;
    private double fallbackAngleRads = 0.0;
    private double lastErrorRad = 0.0;
    private double lastFrameTimestamp = -1;
    private int selectedCell = 0;

    // PUBLIC VARS
    public static double lastKnownAngleRads = 0.0;
    public Mode mode = Mode.HOLD_ANGLE;
    public double targetAngleRads = 0.0;
    public double manualPower = 0.0;
    public boolean targetVisible = false;
    public double distanceToTargetIn = Double.NaN;
 

    public static class LastKnownTargetPos {
        public final double X, Y, Z, RX, RY, RZ;

        public LastKnownTargetPos(double X, double Y, double Z, double RX, double RY, double RZ) {
            this.X = X;
            this.Y = Y;
            this.Z = Z;
            this.RX = RX;
            this.RY = RY;
            this.RZ = RZ;
        }
    }

    public LastKnownTargetPos lastKnownTargetPos = null;

    public boolean RedOrBlueSide = true; // Red == true, Blue == false

    public void setAngleSource(AngleSource source) {
        angleSource = source;
    }

    public void init(boolean startCentered) {
        double a = currentAngle();
        if (startCentered && !hasRealFeedback()) a = 0.0;
        estimatedAngleRads = a;
        commandedAngleRads = a;
        targetAngleRads    = a;
        lastKnownAngleRads = a;
        servo.setPower(0.0);
    }

    public void start() {
        limelight.setPollRateHz(100);
        limelight.start();
        sinceLastSeen.reset();
        loopTimer.reset();
        servo.setPower(0.0);
    }

    public void stop() {
        lastKnownAngleRads = currentAngle();
        servo.setPower(0.0);
        limelight.stop();
    }

    // MODE STUFF
    public void setModeTrack() {
        mode = Mode.TRACK;
    }

    public void setModeHold(double angleRads) {
        mode = Mode.HOLD_ANGLE;
        targetAngleRads = clampAngle(angleRads);
    }

    public void setModeManual(double power) {
        mode = Mode.MANUAL;
        manualPower = power;
    }
    public void freeze() {
        commandedAngleRads = currentAngle();
        setModeHold(currentAngle());
    }
    public void setFallbackAngle(double angleRads) {
        fallbackAngleRads = clampAngle(angleRads);
    }

    public void setAlliance(boolean red) {
        RedOrBlueSide = red;
        selectedCell = 0;
        lastFrameTimestamp = -1;
    }

    // CELL SELECT -weird ahh stuff here
    private Cell[] myCells() {
        return RedOrBlueSide ? redCells : blueCells;
    }
    public Cell getSelectedCell() {
        return myCells()[selectedCell];
    }
    public int getSelectedCellIndex() {
        return selectedCell;
    }
    public void selectCell(int index) {
        selectedCell = Math.max(0, Math.min(index, myCells().length - 1));
        lastFrameTimestamp = -1;
        lastErrorRad = Double.MAX_VALUE;
    }
    public void flipCell() { // To call when we know a hive is tipped
        selectCell(1 - selectedCell);
    }

    // STATE - ooohh
    public double getAngleRads() {
        return currentAngle();
    }
    public double getSetpointRads() {
        return commandedAngleRads;
    }
    public double getLastPower() {
        return lastPower;
    }
    public boolean hasRealFeedback() {
        return angleSource != null;
    }
    public boolean isLockedOn() {
        return mode == Mode.TRACK && targetVisible && Math.abs(lastErrorRad) < LOCKED_ON_TOLERANCE_RAD;
    }
    // Re-zero the angle estimate, call this when we manually center the turret
    public void zeroHere() {
        if (angleSource instanceof AxonAngleSource) ((AxonAngleSource) angleSource).zero();
        estimatedAngleRads = 0.0;
        commandedAngleRads = 0.0;
        targetAngleRads    = 0.0;
        lastKnownAngleRads = 0.0;
    }
    public void realign(Limelight3A limelight, MecanumDrive drive) { // !!THIS IS PARTIALLY AI CODE!!
        Pose2d pose = drive.localizer.getPose();
        Cell c = getSelectedCell();
        double fieldAngleToCell = Math.atan2(c.y - pose.position.y, c.x - pose.position.x);
        setFallbackAngle(wrap(fieldAngleToCell - pose.heading.toDouble()));
    }

    // MAIN TURRET LOOP - called every loop
    public void UpdateTurretPos() { // I think this should be right? The math may be off, we'll have to test it
        double dt = clamp(loopTimer.seconds(), 1e-3, 0.1);
        loopTimer.reset();

        switch (mode) {
            case MANUAL:
                targetAngleRads += manualPower * MANUAL_RATE_RAD_PER_S * dt;
                break;
            case TRACK:
                updateTrackTarget();
                break;
            case HOLD_ANGLE:
            default:
                break;
        }
        targetAngleRads = clampAngle(targetAngleRads);

        double maxStep = MAX_SLEW_RAD_PER_S * dt;
        double step = clamp(targetAngleRads - commandedAngleRads, -maxStep, maxStep);
        commandedAngleRads += step;

        double power = computePower(commandedAngleRads - currentAngle());
        writePower(power, dt);

        lastKnownAngleRads = currentAngle();
    }

    private void updateTrackTarget() { // !!THIS IS AI CODE!!
        LLResult result = limelight.getLatestResult();

        int[] counts = new int[2];
        double[] txSumDeg = new double[2];
        double[] distSumIn = new double[2];
        LLResultTypes.FiducialResult[] firstTag = new LLResultTypes.FiducialResult[2];

        if (result != null && result.isValid()) {
            Cell[] cells = myCells();
            for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
                for (int c = 0; c < 2; c++) {
                    if (!cells[c].owns(f.getFiducialId())) continue;
                    counts[c]++;
                    txSumDeg[c] += f.getTargetXDegrees();
                    double d = distanceIn(f);
                    if (!Double.isNaN(d)) distSumIn[c] += d;
                    if (firstTag[c] == null) firstTag[c] = f;
                }
            }
        }

        int other = 1 - selectedCell;
        if (counts[selectedCell] == 0 && counts[other] > 0) selectCell(other);

        targetVisible = counts[selectedCell] > 0 && result != null && result.getStaleness() < MAX_STALENESS_MS;

        if (targetVisible) {
            sinceLastSeen.reset();
            storeTargetPose(firstTag[selectedCell]);
            distanceToTargetIn = distSumIn[selectedCell] / counts[selectedCell];

            double ts = result.getTimestamp();
            if (ts != lastFrameTimestamp) {
                lastFrameTimestamp = ts;
                double txRad = Math.toRadians(txSumDeg[selectedCell] / counts[selectedCell]) - AIM_OFFSET_RAD;

                if (CAMERA_ON_TURRET) {
                    lastErrorRad = txRad;
                    if (Math.abs(txRad) > TX_DEADBAND_RAD) {
                        targetAngleRads = currentAngle() + TX_SIGN * TRACK_GAIN * txRad;
                    }
                } else {
                    double bearing = TX_SIGN * txRad + CAMERA_YAW_OFFSET_RAD;
                    lastErrorRad = bearing - currentAngle();
                    if (Math.abs(lastErrorRad) > TX_DEADBAND_RAD) {
                        targetAngleRads = bearing;
                    }
                }
            }
        } else if (sinceLastSeen.seconds() > LOST_TARGET_TIMEOUT_S) {
            targetAngleRads = fallbackAngleRads;   // odometry aim
            lastErrorRad = Double.MAX_VALUE;
            distanceToTargetIn = Double.NaN;
        }
        // else: briefly lost, keep the last target (not sure what it meant here?)
    }
    private static double distanceIn(LLResultTypes.FiducialResult f) { // !!THIS IS AI CODE!!
        Pose3D p = f.getTargetPoseCameraSpace();
        if (p == null) return Double.NaN;
        Position pos = p.getPosition().toUnit(DistanceUnit.INCH);
        return Math.sqrt(pos.x * pos.x + pos.y * pos.y + pos.z * pos.z);
    }
    private void storeTargetPose(LLResultTypes.FiducialResult tag) {
        Pose3D p = tag.getTargetPoseRobotSpace();
        if (p == null) return;
        lastKnownTargetPos = new LastKnownTargetPos(
                p.getPosition().x, p.getPosition().y, p.getPosition().z,
                p.getOrientation().getYaw(AngleUnit.RADIANS),
                p.getOrientation().getPitch(AngleUnit.RADIANS),
                p.getOrientation().getRoll(AngleUnit.RADIANS));
    }

    // SERVO HELPERS
    private double currentAngle() {
        return angleSource != null ? angleSource.getAngleRads() : estimatedAngleRads;
    }

    private double computePower(double errorRad) {
        if (Math.abs(errorRad) < POWER_DEADBAND_RAD) return 0.0;
        double p = KP * errorRad;
        if (Math.abs(p) < MIN_POWER) p = Math.signum(errorRad) * MIN_POWER;
        return clamp(p, -MAX_POWER, MAX_POWER);
    }

    private void writePower(double power, double dt) {
        double angle = currentAngle();

        // Soft limits: never push further into an end stop
        if (angle >= MAX_ANGLE_RAD && power > 0) power = 0.0;
        if (angle <= MIN_ANGLE_RAD && power < 0) power = 0.0;

        servo.setPower(POWER_SIGN * power);
        lastPower = power;

        if (angleSource == null) {
            estimatedAngleRads += power * (SERVO_MAX_RAD_PER_S / GEAR_RATIO) * dt;
        }
    }

    // HELPER METHODS
    private static double clampAngle(double a) { return clamp(a, MIN_ANGLE_RAD, MAX_ANGLE_RAD); }
    private static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }
    private static double wrap(double a) { return Math.atan2(Math.sin(a), Math.cos(a)); }

}