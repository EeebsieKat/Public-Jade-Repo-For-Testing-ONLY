package org.firstinspires.ftc.teamcode.DriveCode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Wheels;
import org.firstinspires.ftc.teamcode.FieldModel;

@Config
public class FieldAlign {

    // ---- Gains & tolerances: tune these live in FTC Dashboard ----
    public static double DRIVE_GAIN      = 0.06;  // motor power per inch of field error (DRIVE)
    public static double MAX_TRANSLATE   = 0.45;  // cap on translational power (DRIVE)
    public static double TURN_GAIN       = 0.010; // power per degree of heading error
    public static double MAX_TURN        = 0.35;  // cap on rotational power
    public static double HOLD_GAIN       = 0.05;  // power per inch of position error (FINE)
    public static double MAX_HOLD        = 0.25;  // cap on hold power (FINE)
    public static double POS_TOL_IN      = 2.0;   // "arrived" translation tolerance
    public static double HEADING_TOL_DEG = 3.0;   // "arrived" heading tolerance (odometry phase)
    public static double AIM_GAIN        = 0.012; // power per degree of limelight tx
    public static double AIM_OFFSET_DEG  = 0.0;   // camera-vs-shooter boresight offset
    public static double AIM_TOL_DEG     = 1.0;   // fine-aim tolerance on tx
    public static double AIM_SETTLE_SEC  = 0.3;   // must hold aim this long before DONE
    public static double STICK_OVERRIDE  = 0.15;  // driver stick magnitude that cancels align

    public enum Phase { OFF, DRIVE, FINE, DONE }

    private Phase phase = Phase.OFF;
    private Pose2d target = null;
    private final ElapsedTime settleTimer = new ElapsedTime();
    private boolean rumbled = false;

    // telemetry state
    private double lastDistIn = 0;
    private double lastHeadingErrDeg = 0;
    private Double lastTx = null;

    public boolean isActive() { return phase != Phase.OFF; }
    public Phase getPhase()   { return phase; }
    public Pose2d getTarget(){ return target; }

    /** Call on your align button press (edge-detected). Uses the current odometry pose. */
    public void requestAlign(Wheels wheels) {
        Pose2d pose = wheels.getPose();
        int quadrant = FieldModel.quadrantOf(pose);
        target = FieldModel.targetForQuadrant(quadrant);
        phase = Phase.DRIVE;
        settleTimer.reset();
        rumbled = false;
    }

    public void cancel() { phase = Phase.OFF; }

    /**
     * Call once per loop while isActive(), INSTEAD of wheels.TeleOP_Drive(pad).
     * Writes motor powers through wheels.driveRaw() using the same mixer formula,
     * so the strafe-compensation filter in Wheels is not fighting the controller.
     * Any driver stick movement beyond STICK_OVERRIDE cancels instantly.
     */
    public void update(Gamepad pad, Wheels wheels, LimelightTagReader tagReader) {
        if (phase == Phase.OFF) return;

        // Driver override: moving the sticks takes control back immediately.
        double stickFwd   = deadband(-pad.left_stick_y);
        double stickRight = deadband(pad.left_stick_x);
        double stickTurn  = deadband(pad.right_stick_x);
        if (Math.hypot(stickFwd, stickRight) >= STICK_OVERRIDE
                || Math.abs(stickTurn) >= STICK_OVERRIDE) {
            cancel();
            return;
        }

        // Odometry keeps updating even though TeleOP_Drive is bypassed.
        wheels.getDrive().updatePoseEstimate();
        Pose2d pose = wheels.getPose();

        double ex = target.position.x - pose.position.x;
        double ey = target.position.y - pose.position.y;
        double headingErrDeg = Math.toDegrees(target.heading.minus(pose.heading));
        Double tx = tagReader.getBestTx(); // degrees; + = tag right of crosshair

        double fwd, right, turn;
        if (phase == Phase.DRIVE) {
            // Field-frame velocity command, rotated into the robot frame.
            double vx = limit(DRIVE_GAIN * ex, MAX_TRANSLATE);
            double vy = limit(DRIVE_GAIN * ey, MAX_TRANSLATE);
            double h = pose.heading.toDouble();
            fwd   =  Math.cos(h) * vx + Math.sin(h) * vy;
            right =  Math.sin(h) * vx - Math.cos(h) * vy;      // RR +y is LEFT, mixer 'right' is +
            turn  = -limit(TURN_GAIN * headingErrDeg, MAX_TURN); // mixer turn+ = clockwise

            if (Math.hypot(ex, ey) <= POS_TOL_IN
                    && Math.abs(headingErrDeg) <= HEADING_TOL_DEG) {
                phase = Phase.FINE;
                settleTimer.reset();
            }
        } else {
            // FINE / DONE: the limelight owns heading, odometry holds position.
            double vx = limit(HOLD_GAIN * ex, MAX_HOLD);
            double vy = limit(HOLD_GAIN * ey, MAX_HOLD);
            double h = pose.heading.toDouble();
            fwd   =  Math.cos(h) * vx + Math.sin(h) * vy;
            right =  Math.sin(h) * vx - Math.cos(h) * vy;

            if (tx != null) {
                double aimErr = tx + AIM_OFFSET_DEG;
                turn = limit(AIM_GAIN * aimErr, MAX_TURN); // tag right of crosshair -> rotate CW
                if (Math.abs(aimErr) <= AIM_TOL_DEG) {
                    if (settleTimer.seconds() >= AIM_SETTLE_SEC) {
                        if (phase == Phase.FINE) phase = Phase.DONE;
                        if (!rumbled) { rumbled = true; pad.rumble(250); }
                    }
                } else {
                    settleTimer.reset();
                }
            } else {
                // No tag in view right now: fall back to odometry heading hold.
                turn = -limit(TURN_GAIN * headingErrDeg, MAX_TURN);
            }
        }

        // Same mixer as Wheels.TeleOP_Drive.
        double fl = fwd + turn + right;
        double fr = fwd - turn - right;
        double bl = fwd + turn - right;
        double br = fwd - turn + right;
        double peak = Math.max(
                Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br)));
        double scale = 1.0 / Math.max(1.0, peak);
        wheels.driveRaw(fl * scale, fr * scale, bl * scale, br * scale);

        lastDistIn = Math.hypot(ex, ey);
        lastHeadingErrDeg = headingErrDeg;
        lastTx = tx;
    }

    public void addTelemetry(Telemetry t) {
        if (phase == Phase.OFF) return;
        t.addData("Align phase", phase);
        if (target != null) {
            t.addData("Align target", "%.1f, %.1f in @ %.1f deg",
                    target.position.x, target.position.y, Math.toDegrees(target.heading.toDouble()));
        }
        t.addData("Align dist", "%.1f in", lastDistIn);
        t.addData("Align hdg err", "%.1f deg", lastHeadingErrDeg);
        t.addData("Align tx", lastTx == null ? "none" : String.format("%.1f deg", lastTx));
    }

    private static double deadband(double v) {
        return Math.abs(v) < 0.05 ? 0.0 : v;
    }

    private static double limit(double v, double cap) {
        return Math.max(-cap, Math.min(cap, v));
    }

    private static double normDeg(double d) {
        d %= 360.0;
        if (d > 180.0) d -= 360.0;
        else if (d < -180.0) d += 360.0;
        return d;
    }
}
