package org.firstinspires.ftc.teamcode.DriveCode.hardware;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.RobotConstants;

public class Wheels {
    // During a strafe, CROSS_GAIN trims forward/backward creep (power per inch/sec).
    private static final double CROSS_GAIN = 0.018;
    // Clockwise trim per rad/sec of unwanted counterclockwise rotation.
    private static final double TURN_GAIN = 0.22;
    private static final double MAX_CROSS_TRIM = 0.16;
    private static final double MAX_TURN_TRIM = 0.14;
    private static final double FILTER_SECONDS = 0.07;

    private final MecanumDrive drive;
    public DcMotor FLMotor, FRMotor, BRMotor, BLMotor;
    private long lastUpdate;
    private double forwardSpeed, rightSpeed, ccwRate;

    public Wheels(HardwareMap hardwareMap) {
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        FLMotor = drive.leftFront;
        FRMotor = drive.rightFront;
        BLMotor = drive.leftBack;
        BRMotor = drive.rightBack;
        setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        for (DcMotor motor : new DcMotor[] {FLMotor, FRMotor, BLMotor, BRMotor}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    public void TeleOP_Drive(Gamepad pad) {
        PoseVelocity2d v = drive.updatePoseEstimate(); // One localizer update per loop.
        long now = System.nanoTime();
        double dt = (now - lastUpdate) * 1e-9;
        boolean fresh = lastUpdate != 0 && dt > 0 && dt <= 0.15;
        lastUpdate = now;

        double forward = deadband(-pad.left_stick_y);
        double right = deadband(pad.left_stick_x);
        double turn = deadband(pad.right_stick_x); // Positive is clockwise in this mixer.
        double stick = Math.hypot(forward, right);

        // Comparisons also reject NaN. Large spikes and long loop gaps clear the filter.
        boolean usable = v != null
                && Math.hypot(v.linearVel.x, v.linearVel.y) <= 2.0 * MecanumDrive.PARAMS.maxWheelVel
                && Math.abs(v.angVel) <= Math.toRadians(150);
        if (stick >= 0.10 && turn == 0 && fresh && usable) {
            double alpha = dt / (FILTER_SECONDS + dt);
            forwardSpeed += alpha * (v.linearVel.x - forwardSpeed);
            rightSpeed += alpha * (-v.linearVel.y - rightSpeed); // Road Runner +Y is left.
            ccwRate += alpha * (v.angVel - ccwRate);

            // Unit vector perpendicular to the stick, including diagonal commands.
            double normalForward = -right / stick;
            double normalRight = forward / stick;
            double crossSpeed = forwardSpeed * normalForward + rightSpeed * normalRight;
            double strength = Math.min(1.0, stick);
            double crossTrim = limit(-CROSS_GAIN * crossSpeed, MAX_CROSS_TRIM * strength);
            forward += crossTrim * normalForward;
            right += crossTrim * normalRight;
            turn = limit(TURN_GAIN * ccwRate, MAX_TURN_TRIM * strength);
        } else {
            forwardSpeed = rightSpeed = ccwRate = 0;
        }

        double fl = forward + turn + right;
        double fr = forward - turn - right;
        double bl = forward + turn - right;
        double br = forward - turn + right;
        double peak = Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br)));
        double scale = (pad.right_bumper ? RobotConstants.WheelsConstants.WHEELS_SLOW_MODE_PERCENT : 1.0)
                / Math.max(1.0, peak);
        writePowers(fl * scale, fr * scale, bl * scale, br * scale);
    }

    private static double deadband(double value) {
        return Math.abs(value) < 0.05 ? 0.0 : value;
    }

    private static double limit(double value, double cap) {
        return Math.max(-cap, Math.min(cap, value));
    }

    void setSafePower(DcMotor motor, double targetPower){
        final double SLEW_RATE = 0.2;
        double currentPower = motor.getPower();
        double desiredChange = targetPower - currentPower;
        double limitedChange = Math.max(-SLEW_RATE, Math.min(desiredChange, SLEW_RATE));
        motor.setPower(currentPower += limitedChange);
    }

    private void writePowers(double fl, double fr, double bl, double br) {
        FLMotor.setPower(fl);
        FRMotor.setPower(fr);
        BLMotor.setPower(bl);
        BRMotor.setPower(br);
    }

    public void driveRaw(double fl, double fr, double bl, double br) {
        lastUpdate = 0; // Start the assist fresh when TeleOp takes over again.
        writePowers(fl, fr, bl, br);
    }

    public void stop() {
        driveRaw(0, 0, 0, 0);
    }

    public boolean isDriving() {
        return Math.abs(FLMotor.getPower()) > 0.01 ||
                Math.abs(FRMotor.getPower()) > 0.01 ||
                Math.abs(BLMotor.getPower()) > 0.01 ||
                Math.abs(BRMotor.getPower()) > 0.01;
    }

    public void setMode(DcMotor.RunMode mode) {
        FLMotor.setMode(mode);
        FRMotor.setMode(mode);
        BLMotor.setMode(mode);
        BRMotor.setMode(mode);
    }

    public MecanumDrive getDrive() { return drive; }

    public Pose2d getPose() { return drive.localizer.getPose(); }

    public void setPose(Pose2d pose) { drive.localizer.setPose(pose); }

    public void display_telemetry(Telemetry telemetry) {
        telemetry.addData("Localizer", drive.localizer.getClass().getSimpleName());
        telemetry.addData("FrontLeftPower", FLMotor.getPower());
        telemetry.addData("FrontRightPower", FRMotor.getPower());
        telemetry.addData("BackLeftPower", BLMotor.getPower());
        telemetry.addData("BackRightPower", BRMotor.getPower());
    }
}