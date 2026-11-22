package org.firstinspires.ftc.teamcode.DriveCode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.LimelightTagReader;

import java.util.List;

@Config
public class LimelightAlign {

    public enum AimMode { VISION, ODOMETRY, AUTO }

    //----Aim Mode---///

    public static AimMode AIM_MODE = AimMode.AUTO;
    public static boolean ALLIANCE_BLUE = true;
    public static boolean DEFAULT_CELL_AUDIENCE_SIDE = true;

    //----Field Geometry (inches, FTC frame: origin center, +X audience, +Y blue wall)---///

    public static double HIVE_Y_OFFSET_IN = 12.4;
    public static double CELL_X_OFFSET_IN = 9.4;
    public static double TAG_HEIGHT_IN = 40.0;
    public static int RED_FAR_FIRST_ID = 30;
    public static int RED_AUDIENCE_FIRST_ID = 34;
    public static int BLUE_AUDIENCE_FIRST_ID = 38;
    public static int BLUE_FAR_FIRST_ID = 42;

    //----Robot Geometry (inches, robot frame: +X forward, +Y left)---///

    public static double CAMERA_FORWARD_IN = 0.0;
    public static double CAMERA_LEFT_IN = 0.0;
    public static double CAMERA_HEIGHT_IN = 10.0;
    public static double CAMERA_PITCH_DEG = 0.0;
    public static double CAMERA_YAW_OFFSET_DEG = 0.0;
    public static double SHOOTER_FORWARD_IN = 0.0;
    public static double SHOOTER_LEFT_IN = 0.0;
    public static double SHOOTER_YAW_OFFSET_DEG = 0.0;
    public static double SHOOTER_OFFSET_IN = 0.0;

    //----Pinpoint---///

    public static String PINPOINT_NAME = "odo";
    public static double POD_X_OFFSET_MM = 106.0;
    public static double POD_Y_OFFSET_MM = 150.0;
    public static boolean POD_X_REVERSED = true;
    public static boolean POD_Y_REVERSED = false;
    public static double START_X_IN = 0.0;
    public static double START_Y_IN = 0.0;
    public static double START_HEADING_DEG = 0.0;

    //----Vision Fusion---///

    public static boolean FUSION_ENABLED = true;
    public static boolean FIRST_FIX_HARD = true;
    public static double FUSION_MAX_SPEED_IN_S = 8.0;
    public static double FUSION_MAX_TURN_DEG_S = 30.0;
    public static double FUSION_MAX_AGE_MS = 150.0;
    public static double FUSION_MAX_JUMP_IN = 30.0;
    public static double FUSION_MAX_RANGE_IN = 120.0;
    public static int FUSION_CONSENSUS_FRAMES = 3;
    public static double FUSION_TAU_S = 1.0;

    //----Turn Control---///

    public static double TURN_GAIN = 0.04;
    public static double TURN_KD = 0.003;
    public static double TURN_MIN_POWER = 0.12;
    public static double TURN_MAX_POWER = 0.45;
    public static double TX_TOLERANCE_DEG = 0.8;
    public static double TX_EXIT_TOLERANCE_DEG = 2.5;
    public static double TX_FILTER = 0.5;
    public static double SETTLE_MS = 150;
    public static double SEARCH_POWER = 0.15;
    public static double INITIAL_SEARCH_DIRECTION = 1.0;

    //----Vision Targeting---///

    public static boolean USE_ANY_TAG = true;
    public static double DEFAULT_TARGET_TX = 0.0;
    public static double DEFAULT_TARGET_TY = 0.0;
    public static double TY_GAIN = 0.03;
    public static double TY_TOLERANCE_DEG = 0.5;
    public static double DRIVE_WHEN_WITHIN_DEG = 10.0;
    public static double MIN_POWER = 0.08;
    public static double MAX_POWER = 0.3;
    public static double POWER_PER_SECOND = 1.0;
    public static int POLL_RATE_HZ = 100;

    //----Hardware---///

    HardwareMap hardwareMap;
    private LimelightTagReader tagReader;
    private GoBildaPinpointDriver pinpoint;
    private DcMotor FLMotor, FRMotor, BRMotor, BLMotor;
    double[] speeds = new double[4];
    private double Max;

    //----Pose State---///

    private double robotX = 0.0;
    private double robotY = 0.0;
    private double robotHeadingRad = 0.0;
    private double speedInS = 0.0;
    private double turnDegS = 0.0;
    private boolean pinpointReady = false;
    private boolean activeCellAudienceSide = DEFAULT_CELL_AUDIENCE_SIDE;
    private double goalX = 0.0;
    private double goalY = 0.0;
    private double distanceToGoal = Double.NaN;
    private double bearingErrorDeg = Double.NaN;

    //----Fusion State---///

    private double lastFixTimestamp = -1.0;
    private int consensus = 0;
    private boolean everCorrected = false;
    private double lastFixX = Double.NaN;
    private double lastFixY = Double.NaN;
    private double lastFixError = Double.NaN;
    private String fixStatus = "none";
    private final ElapsedTime fixTimer = new ElapsedTime();

    //----Align State---///

    private double txError = 0.0;
    private double tyError = 0.0;
    private boolean visionFresh = false;
    private int visionTagId = -1;
    private String source = "OFF";
    private boolean isAligning = false;
    private boolean isAligned = false;
    private double drive = 0.0;
    private double turn = 0.0;
    private double powerStep = 0.0;
    private double lastSeenTx = Double.NaN;
    private double distanceIn = Double.NaN;
    private double txFiltered = Double.NaN;
    private double txRate = 0.0;
    private boolean txSettled = false;
    private final ElapsedTime slewTimer = new ElapsedTime();
    private final ElapsedTime rateTimer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();

    public LimelightAlign(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

        tagReader = new LimelightTagReader(this.hardwareMap, "awesome_sauce_apriltags");
        tagReader.start();
        LimelightTagReader.limelight.setPollRateHz(POLL_RATE_HZ);

        pinpoint = this.hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);
        pinpoint.setOffsets(POD_X_OFFSET_MM, POD_Y_OFFSET_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        pinpoint.setEncoderDirections(
                POD_X_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                POD_Y_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();
        setFieldPose(START_X_IN, START_Y_IN, START_HEADING_DEG);

        FLMotor = this.hardwareMap.get(DcMotor.class, "LF");
        FRMotor = this.hardwareMap.get(DcMotor.class, "RF");
        BRMotor = this.hardwareMap.get(DcMotor.class, "RB");
        BLMotor = this.hardwareMap.get(DcMotor.class, "LB");
    }//LimelightAlign

    //----Update---///

    public boolean update(Gamepad gamepad) {
        updateOdometry();
        LLResult result = LimelightTagReader.limelight.getLatestResult();
        updateVision(result);
        updateGoal();

        isAligning = gamepad.dpad_up;
        powerStep = POWER_PER_SECOND * Math.min(slewTimer.seconds(), 0.1);
        slewTimer.reset();

        if (!isAligning) {
            isAligned = false;
            txSettled = false;
            txFiltered = Double.NaN;
            drive = 0.0;
            turn = 0.0;
            source = "OFF";
            return false;
        }

        boolean useVision = (AIM_MODE == AimMode.VISION) || (AIM_MODE == AimMode.AUTO && visionFresh);
        boolean useOdometry = (AIM_MODE == AimMode.ODOMETRY) || (AIM_MODE == AimMode.AUTO && !visionFresh && pinpointReady);

        double wantDrive = 0.0;
        double wantTurn;

        if (useVision && visionFresh) {
            source = "VISION";
            lastSeenTx = txError;
            filterTx(txError);
            wantTurn = turnCommand();
            if (Math.abs(tyError) > TY_TOLERANCE_DEG && Math.abs(txError) < DRIVE_WHEN_WITHIN_DEG) {
                wantDrive = clamp(TY_GAIN * tyError);
            }
        } else if (useOdometry && !Double.isNaN(bearingErrorDeg)) {
            source = "ODOMETRY";
            filterTx(-bearingErrorDeg);
            wantTurn = turnCommand();
        } else {
            source = "SEARCH";
            txFiltered = Double.NaN;
            txSettled = false;
            isAligned = false;
            drive = slew(drive, 0.0);
            turn = Double.isNaN(lastSeenTx) ? Math.copySign(SEARCH_POWER, INITIAL_SEARCH_DIRECTION) : Math.copySign(SEARCH_POWER, lastSeenTx);
            alignDrive(drive, turn);
            return true;
        }

        isAligned = txSettled;
        drive = slew(drive, wantDrive);
        turn = wantTurn;
        alignDrive(drive, turn);
        return true;
    }//update

    //----Odometry---///

    private void updateOdometry() {
        pinpoint.update();
        pinpointReady = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        if (!pinpointReady) {
            return;
        }
        robotX = pinpoint.getPosX(DistanceUnit.INCH);
        robotY = pinpoint.getPosY(DistanceUnit.INCH);
        robotHeadingRad = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
        speedInS = Math.hypot(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH));
        turnDegS = Math.toDegrees(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
    }//updateOdometry

    public void setFieldPose(double xIn, double yIn, double headingDeg) {
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, xIn, yIn, AngleUnit.DEGREES, headingDeg));
        robotX = xIn;
        robotY = yIn;
        robotHeadingRad = Math.toRadians(headingDeg);
        everCorrected = false;
        consensus = 0;
    }//setFieldPose

    public void setHeadingDeg(double headingDeg) {
        pinpoint.setHeading(headingDeg, AngleUnit.DEGREES);
        robotHeadingRad = Math.toRadians(headingDeg);
    }//setHeadingDeg

    private void updateGoal() {
        double hiveY = ALLIANCE_BLUE ? HIVE_Y_OFFSET_IN : -HIVE_Y_OFFSET_IN;
        goalX = activeCellAudienceSide ? CELL_X_OFFSET_IN : -CELL_X_OFFSET_IN;
        goalY = hiveY;

        if (!pinpointReady) {
            distanceToGoal = Double.NaN;
            bearingErrorDeg = Double.NaN;
            return;
        }

        double cosH = Math.cos(robotHeadingRad);
        double sinH = Math.sin(robotHeadingRad);
        double shooterX = robotX + SHOOTER_FORWARD_IN * cosH - SHOOTER_LEFT_IN * sinH;
        double shooterY = robotY + SHOOTER_FORWARD_IN * sinH + SHOOTER_LEFT_IN * cosH;
        double dx = goalX - shooterX;
        double dy = goalY - shooterY;
        distanceToGoal = Math.hypot(dx, dy);
        double desired = Math.atan2(dy, dx);
        double current = robotHeadingRad + Math.toRadians(SHOOTER_YAW_OFFSET_DEG);
        bearingErrorDeg = Math.toDegrees(wrap(desired - current));
    }//updateGoal

    //----Vision---///

    private void updateVision(LLResult result) {
        visionFresh = false;
        visionTagId = -1;

        if (result == null || !result.isValid()) {
            return;
        }
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null || tags.isEmpty()) {
            return;
        }

        double ageMs = result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency() + result.getParseLatency();
        LLResultTypes.FiducialResult best = bestTag(tags);
        if (best == null) {
            return;
        }

        int id = best.getFiducialId();
        boolean ourHive = isOurHive(id);
        if (ourHive) {
            activeCellAudienceSide = isAudienceSide(id);
        }

        double txRaw = best.getTargetXDegreesNoCrosshair();
        double tyRaw = best.getTargetYDegreesNoCrosshair();
        double range = horizontalRange(best, tyRaw);
        distanceIn = range;

        boolean fresh = ageMs <= FUSION_MAX_AGE_MS;
        if (fresh && (ourHive || (USE_ANY_TAG && AIM_MODE == AimMode.VISION))) {
            visionFresh = true;
            visionTagId = id;
            txError = txRaw - DEFAULT_TARGET_TX - offsetTx(range);
            tyError = tyRaw - DEFAULT_TARGET_TY;
        }

        if (FUSION_ENABLED && pinpointReady && !Double.isNaN(range)) {
            fuse(result, id, txRaw, range, ageMs);
        }
    }//updateVision

    private void fuse(LLResult result, int id, double txRaw, double range, double ageMs) {
        double stamp = result.getTimestamp();
        if (stamp == lastFixTimestamp) {
            return;
        }
        lastFixTimestamp = stamp;

        double[] tagXY = tagFieldXY(id);
        if (tagXY == null) {
            fixStatus = "unknown tag";
            consensus = 0;
            return;
        }
        if (ageMs > FUSION_MAX_AGE_MS) {
            fixStatus = "stale";
            consensus = 0;
            return;
        }
        if (range > FUSION_MAX_RANGE_IN) {
            fixStatus = "too far";
            consensus = 0;
            return;
        }
        if (speedInS > FUSION_MAX_SPEED_IN_S || Math.abs(turnDegS) > FUSION_MAX_TURN_DEG_S) {
            fixStatus = "moving";
            consensus = 0;
            return;
        }

        double bearing = robotHeadingRad + Math.toRadians(CAMERA_YAW_OFFSET_DEG) - Math.toRadians(txRaw);
        double camX = tagXY[0] - range * Math.cos(bearing);
        double camY = tagXY[1] - range * Math.sin(bearing);
        double cosH = Math.cos(robotHeadingRad);
        double sinH = Math.sin(robotHeadingRad);
        double fixX = camX - (CAMERA_FORWARD_IN * cosH - CAMERA_LEFT_IN * sinH);
        double fixY = camY - (CAMERA_FORWARD_IN * sinH + CAMERA_LEFT_IN * cosH);

        lastFixX = fixX;
        lastFixY = fixY;
        lastFixError = Math.hypot(fixX - robotX, fixY - robotY);

        if (everCorrected && lastFixError > FUSION_MAX_JUMP_IN) {
            fixStatus = "jump rejected";
            consensus = 0;
            return;
        }

        consensus++;
        if (consensus < FUSION_CONSENSUS_FRAMES) {
            fixStatus = "consensus " + consensus;
            return;
        }

        double alpha;
        if (!everCorrected && FIRST_FIX_HARD) {
            alpha = 1.0;
        } else {
            double dt = fixTimer.seconds();
            alpha = 1.0 - Math.exp(-dt / FUSION_TAU_S);
        }
        fixTimer.reset();

        double newX = robotX + alpha * (fixX - robotX);
        double newY = robotY + alpha * (fixY - robotY);
        pinpoint.setPosX(newX, DistanceUnit.INCH);
        pinpoint.setPosY(newY, DistanceUnit.INCH);
        robotX = newX;
        robotY = newY;
        everCorrected = true;
        fixStatus = String.format("applied a=%.2f", alpha);
    }//fuse

    private double horizontalRange(LLResultTypes.FiducialResult tag, double ty) {
        double dz = TAG_HEIGHT_IN - CAMERA_HEIGHT_IN;
        Pose3D camPose = tag.getCameraPoseTargetSpace();
        if (camPose != null) {
            Position p = camPose.getPosition().toUnit(DistanceUnit.INCH);
            double r = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            if (Double.isFinite(r) && r > 1.0) {
                double h2 = r * r - dz * dz;
                if (h2 > 1.0) {
                    return Math.sqrt(h2);
                }
            }
        }
        double angle = Math.toRadians(CAMERA_PITCH_DEG + ty);
        if (Math.abs(Math.tan(angle)) < 1e-6) {
            return Double.NaN;
        }
        double d = dz / Math.tan(angle);
        return d > 0.0 ? d : Double.NaN;
    }//horizontalRange

    private LLResultTypes.FiducialResult bestTag(List<LLResultTypes.FiducialResult> tags) {
        LLResultTypes.FiducialResult best = null;
        boolean bestOurs = false;
        double bestArea = -1.0;

        for (LLResultTypes.FiducialResult tag : tags) {
            int id = tag.getFiducialId();
            boolean ours = isOurHive(id);
            boolean known = tagFieldXY(id) != null;
            if (!known && !USE_ANY_TAG) {
                continue;
            }
            double area = tag.getTargetArea();
            if (best == null || (ours && !bestOurs) || (ours == bestOurs && area > bestArea)) {
                best = tag;
                bestOurs = ours;
                bestArea = area;
            }
        }
        return best;
    }//bestTag

    //----Field Map---///

    private int cellIndex(int id) {
        if (id >= RED_FAR_FIRST_ID && id < RED_FAR_FIRST_ID + 4) return 0;
        if (id >= RED_AUDIENCE_FIRST_ID && id < RED_AUDIENCE_FIRST_ID + 4) return 1;
        if (id >= BLUE_AUDIENCE_FIRST_ID && id < BLUE_AUDIENCE_FIRST_ID + 4) return 2;
        if (id >= BLUE_FAR_FIRST_ID && id < BLUE_FAR_FIRST_ID + 4) return 3;
        return -1;
    }//cellIndex

    private boolean isOurHive(int id) {
        int c = cellIndex(id);
        if (c < 0) return false;
        return ALLIANCE_BLUE ? (c >= 2) : (c <= 1);
    }//isOurHive

    private boolean isAudienceSide(int id) {
        int c = cellIndex(id);
        return c == 1 || c == 2;
    }//isAudienceSide

    private double[] tagFieldXY(int id) {
        int c = cellIndex(id);
        if (c < 0) return null;
        double x = (c == 1 || c == 2) ? CELL_X_OFFSET_IN : -CELL_X_OFFSET_IN;
        double y = (c >= 2) ? HIVE_Y_OFFSET_IN : -HIVE_Y_OFFSET_IN;
        return new double[]{x, y};
    }//tagFieldXY

    //----Turn Control---///

    private double turnCommand() {
        double err = txFiltered;
        double absErr = Math.abs(err);

        if (txSettled) {
            if (absErr > TX_EXIT_TOLERANCE_DEG) {
                txSettled = false;
            } else {
                return 0.0;
            }
        } else if (absErr <= TX_TOLERANCE_DEG) {
            if (settleTimer.milliseconds() >= SETTLE_MS) {
                txSettled = true;
                return 0.0;
            }
        } else {
            settleTimer.reset();
        }

        if (absErr <= TX_TOLERANCE_DEG) {
            return 0.0;
        }

        double cmd = TURN_GAIN * err + Math.copySign(TURN_MIN_POWER, err) - TURN_KD * txRate;
        return Math.max(-TURN_MAX_POWER, Math.min(TURN_MAX_POWER, cmd));
    }//turnCommand

    private void filterTx(double rawError) {
        double dt = rateTimer.seconds();
        rateTimer.reset();
        if (Double.isNaN(txFiltered)) {
            txFiltered = rawError;
            txRate = 0.0;
            settleTimer.reset();
            return;
        }
        double next = TX_FILTER * rawError + (1.0 - TX_FILTER) * txFiltered;
        txRate = (dt > 0.0 && dt < 0.5) ? (next - txFiltered) / dt : 0.0;
        txFiltered = next;
    }//filterTx

    private double offsetTx(double distance) {
        if (SHOOTER_OFFSET_IN == 0.0 || Double.isNaN(distance)) {
            return 0.0;
        }
        return Math.toDegrees(Math.atan2(SHOOTER_OFFSET_IN, distance));
    }//offsetTx

    //----Align Drive---///

    private void alignDrive(double Drive, double Turn) {
        speeds[0] = -Drive + Turn;
        speeds[1] = -Drive - Turn;
        speeds[2] = -Drive + Turn;
        speeds[3] = -Drive - Turn;

        Max = Math.abs(speeds[0]);
        for (int i = 1; i < speeds.length; ++i) {
            if (Max < Math.abs(speeds[i])) Max = Math.abs(speeds[i]);
        }

        if (Max > 1) {
            for (int i = 0; i < speeds.length; ++i) speeds[i] /= Max;
        }

        FLMotor.setPower(speeds[0]);
        FRMotor.setPower(speeds[1]);
        BLMotor.setPower(speeds[2]);
        BRMotor.setPower(speeds[3]);
    }//alignDrive

    private double clamp(double value) {
        double limited = Math.max(-MAX_POWER, Math.min(MAX_POWER, value));
        if (Math.abs(limited) < MIN_POWER) {
            limited = Math.copySign(MIN_POWER, limited);
        }
        return limited;
    }//clamp

    private double slew(double current, double wanted) {
        if (wanted > current + powerStep) {
            return current + powerStep;
        }
        if (wanted < current - powerStep) {
            return current - powerStep;
        }
        return wanted;
    }//slew

    private static double wrap(double rad) {
        while (rad > Math.PI) rad -= 2.0 * Math.PI;
        while (rad < -Math.PI) rad += 2.0 * Math.PI;
        return rad;
    }//wrap

    //----Accessors---///

    public boolean isAligned() {
        return isAligning && isAligned;
    }//isAligned

    public double getDistanceToGoal() {
        return distanceToGoal;
    }//getDistanceToGoal

    public double getBearingErrorDeg() {
        return bearingErrorDeg;
    }//getBearingErrorDeg

    public double getX() {
        return robotX;
    }//getX

    public double getY() {
        return robotY;
    }//getY

    public double getHeadingDeg() {
        return Math.toDegrees(wrap(robotHeadingRad));
    }//getHeadingDeg

    //----Telemetry---///

    public void display_telemetry(Telemetry telemetry) {
        telemetry.addData("Align Status", isAligning ? (isAligned ? "ALIGNED" : source) : "OFF");
        telemetry.addData("Robot Pose", "x %.1f y %.1f h %.1f", robotX, robotY, getHeadingDeg());
        telemetry.addData("Pinpoint", pinpointReady ? "READY" : String.valueOf(pinpoint.getDeviceStatus()));
        telemetry.addData("Goal", "x %.1f y %.1f (%s cell)", goalX, goalY, activeCellAudienceSide ? "audience" : "far");
        telemetry.addData("Goal Distance (in)", "%.1f", distanceToGoal);
        telemetry.addData("Bearing Error (deg)", "%.1f", bearingErrorDeg);
        telemetry.addData("Vision", visionFresh ? ("tag " + visionTagId) : "none");
        telemetry.addData("Vision tx Error", "%.1f", txError);
        telemetry.addData("Vision Range (in)", "%.1f", distanceIn);
        telemetry.addData("Fix", "%s err %.1f", fixStatus, lastFixError);
        telemetry.addData("Turn", "%.2f filt %.2f rate %.1f settled %b", turn, txFiltered, txRate, txSettled);
        tagReader.addTelemetry(telemetry);
    }//display_telemetry

    public void stop() {
        tagReader.stop();
    }//stop
}//LimelightAlign
