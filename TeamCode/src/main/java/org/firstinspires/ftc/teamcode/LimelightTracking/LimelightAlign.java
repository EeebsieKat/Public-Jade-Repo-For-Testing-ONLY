package org.firstinspires.ftc.teamcode.LimelightTracking;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.DriveCode.subsystems.LimelightTagReader;

import java.util.List;

@Config
public class LimelightAlign {

    //----Target Coordinates---///

    public static double TARGET_TX_42 = -6.5;
    public static double TARGET_TY_42 = 0.4;
    public static double TARGET_TX_43 = -3.3;
    public static double TARGET_TY_43 = 0.3;
    public static double TARGET_TX_44 = 1.4;
    public static double TARGET_TY_44 = 0.2;
    public static double TARGET_TX_45 = 4.6;
    public static double TARGET_TY_45 = 0.1;

    //----Tuning---///

    public static double TX_GAIN = 0.03;
    public static double TY_GAIN = 0.03;
    public static double SLOPE_GAIN = 3.0;
    public static double TX_TOLERANCE_DEG = 0.8;
    public static double TY_TOLERANCE_DEG = 0.5;
    public static double SLOPE_TOLERANCE = 0.02;
    public static double MIN_POWER = 0.08;
    public static double MAX_POWER = 0.3;
    public static double POWER_PER_SECOND = 1.0;
    public static double SEARCH_POWER = 0.15;
    public static double KEEP_IN_VIEW_DEG = 18.0;

    HardwareMap hardwareMap;
    private LimelightTagReader tagReader;
    private DcMotor FLMotor, FRMotor, BRMotor, BLMotor;
    double[] speeds = new double[4];
    private double Max;

    private double txError = 0.0;
    private double tyError = 0.0;
    private double slopeError = 0.0;
    private int tagsUsed = 0;
    private boolean isAligning = false;
    private boolean isAligned = false;

    private double drive = 0.0;
    private double strafe = 0.0;
    private double turn = 0.0;
    private double powerStep = 0.0;
    private double lastSeenTx = Double.NaN;
    private ElapsedTime slewTimer = new ElapsedTime();

    private double[] seenTx = new double[4];
    private double[] seenTy = new double[4];
    private double[] wantTx = new double[4];
    private double[] wantTy = new double[4];

    public LimelightAlign(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

        tagReader = new LimelightTagReader(this.hardwareMap, "awesome_sauce_apriltags");
        tagReader.start();

        FLMotor = this.hardwareMap.get(DcMotor.class, "LF");
        FRMotor = this.hardwareMap.get(DcMotor.class, "RF");
        BRMotor = this.hardwareMap.get(DcMotor.class, "RB");
        BLMotor = this.hardwareMap.get(DcMotor.class, "LB");
    }//LimelightAlign

    //----Update---///

    public boolean update(Gamepad gamepad) {
        isAligning = gamepad.dpad_up;
        powerStep = POWER_PER_SECOND * Math.min(slewTimer.seconds(), 0.1);
        slewTimer.reset();

        if (!isAligning) {
            isAligned = false;
            drive = 0.0;
            strafe = 0.0;
            turn = 0.0;
            return false;
        }

        if (!readErrors()) {
            drive = slew(drive, 0.0);
            strafe = slew(strafe, 0.0);
            turn = slew(turn, Double.isNaN(lastSeenTx) ? 0.0 : Math.copySign(SEARCH_POWER, lastSeenTx));
            isAligned = false;
            alignDrive(drive, strafe, turn);
            return true;
        }

        lastSeenTx = txError + averageTargetTx();

        double wantDrive = 0.0;
        double wantStrafe = 0.0;
        double wantTurn = 0.0;

        if (Math.abs(tyError) > TY_TOLERANCE_DEG) {
            wantDrive = clamp(TY_GAIN * tyError);
        }
        if (Math.abs(txError) > TX_TOLERANCE_DEG) {
            wantStrafe = clamp(TX_GAIN * txError);
        }
        if (tagsUsed >= 2 && Math.abs(slopeError) > SLOPE_TOLERANCE) {
            wantTurn = clamp(SLOPE_GAIN * slopeError);
        }
        if (Math.abs(lastSeenTx) > KEEP_IN_VIEW_DEG) {
            wantTurn = Math.copySign(SEARCH_POWER, lastSeenTx);
        }

        isAligned = (wantDrive == 0.0 && wantStrafe == 0.0 && wantTurn == 0.0);

        drive = slew(drive, wantDrive);
        strafe = slew(strafe, wantStrafe);
        turn = slew(turn, wantTurn);

        alignDrive(drive, strafe, turn);
        return true;
    }//update

    //----Align Drive---///

    private void alignDrive(double Drive, double Strafe, double Turn) //same stick conventions as Wheels.TeleOP_Drive
    {
        speeds[0] = -Drive + Turn + Strafe;
        speeds[1] = -Drive - Turn - Strafe;
        speeds[2] = -Drive + Turn - Strafe;
        speeds[3] = -Drive - Turn + Strafe;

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

    //----Limelight Math---///

    private boolean readErrors() {
        txError = 0.0;
        tyError = 0.0;
        slopeError = 0.0;
        tagsUsed = 0;

        LLResult result = LimelightTagReader.limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return false;
        }

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null || tags.isEmpty()) {
            return false;
        }

        for (LLResultTypes.FiducialResult tag : tags) {
            double targetTx = targetTx(tag.getFiducialId());
            double targetTy = targetTy(tag.getFiducialId());

            if (Double.isNaN(targetTx) || tagsUsed >= 4) {
                continue;
            }

            seenTx[tagsUsed] = tag.getTargetXDegreesNoCrosshair();
            seenTy[tagsUsed] = tag.getTargetYDegreesNoCrosshair();
            wantTx[tagsUsed] = targetTx;
            wantTy[tagsUsed] = targetTy;

            txError += seenTx[tagsUsed] - targetTx;
            tyError += seenTy[tagsUsed] - targetTy;
            tagsUsed++;
        }

        if (tagsUsed == 0) {
            return false;
        }

        txError /= tagsUsed;
        tyError /= tagsUsed;

        if (tagsUsed >= 2) {
            slopeError = slope(seenTx, seenTy, tagsUsed) - slope(wantTx, wantTy, tagsUsed);
        }
        return true;
    }//readErrors

    private double averageTargetTx() {
        double sum = 0.0;
        for (int i = 0; i < tagsUsed; i++) {
            sum += wantTx[i];
        }
        return sum / tagsUsed;
    }//averageTargetTx

    private double slope(double[] xs, double[] ys, int n) {
        double meanX = 0.0;
        double meanY = 0.0;
        for (int i = 0; i < n; i++) {
            meanX += xs[i];
            meanY += ys[i];
        }
        meanX /= n;
        meanY /= n;

        double num = 0.0;
        double den = 0.0;
        for (int i = 0; i < n; i++) {
            num += (xs[i] - meanX) * (ys[i] - meanY);
            den += (xs[i] - meanX) * (xs[i] - meanX);
        }
        return den == 0.0 ? 0.0 : num / den;
    }//slope

    private double targetTx(int id) {
        switch (id) {
            case 42: return TARGET_TX_42;
            case 43: return TARGET_TX_43;
            case 44: return TARGET_TX_44;
            case 45: return TARGET_TX_45;
            default: return Double.NaN;
        }
    }//targetTx

    private double targetTy(int id) {
        switch (id) {
            case 42: return TARGET_TY_42;
            case 43: return TARGET_TY_43;
            case 44: return TARGET_TY_44;
            case 45: return TARGET_TY_45;
            default: return Double.NaN;
        }
    }//targetTy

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

    //----Telemetry---///

    public void display_telemetry(Telemetry telemetry) {
        telemetry.addData("Align Status", isAligning ? (isAligned ? "ALIGNED" : (tagsUsed > 0 ? "ALIGNING" : "SEARCHING")) : "OFF");
        telemetry.addData("Align Tags Used", tagsUsed);
        telemetry.addData("Align tx Error", "%.1f", txError);
        telemetry.addData("Align ty Error", "%.1f", tyError);
        telemetry.addData("Align Slope Error", "%.3f", slopeError);
        telemetry.addData("Align Power", "d %.2f s %.2f t %.2f", drive, strafe, turn);
        tagReader.addTelemetry(telemetry);
    }//display_telemetry

    public void stop() {
        tagReader.stop();
    }//stop
}//LimelightAlign
