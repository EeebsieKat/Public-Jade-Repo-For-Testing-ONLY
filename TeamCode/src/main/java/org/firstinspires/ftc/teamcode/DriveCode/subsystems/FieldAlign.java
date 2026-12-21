package org.firstinspires.ftc.teamcode.DriveCode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.DriveCode.hardware.Wheels;

@Config
public class FieldAlign {

    // ---- Gains & tolerances: tune these live in FTC Dashboard ----
    public static double TURN_GAIN = 0.010; // power per degree of heading error
    public static double MAX_TURN = 0.35;  // cap on rotational power
    public static double MIN_TURN = 0.06;  // floor: min power that actually moves the bot
    public static double HEADING_TOL_DEG = 3.0;   // "facing center" tolerance -> hand off to limelight
    public static double AIM_GAIN = 0.012; // power per degree of limelight tx
    public static double AIM_OFFSET_DEG = 0.0;   // camera-vs-shooter boresight offset
    public static double AIM_TOL_DEG = 1.0;   // fine-aim tolerance on tx
    public static double AIM_SETTLE_SEC = 0.3;   // must hold aim this long before DONE
    public static double STICK_OVERRIDE = 0.15;  // driver stick magnitude that cancels align

    public enum Phase { OFF, TURN, LIMELIGHT, DONE }

    private Phase phase = Phase.OFF;
    private double centerHeadingRad = 0;   // heading that points at field center
    private final ElapsedTime settleTimer = new ElapsedTime();
    private boolean rumbled = false;

    // telemetry state
    private double lastHeadingErrDeg = 0;
    private Double lastTx = null;

    public boolean isActive() { return phase != Phase.OFF; }
    public Phase getPhase()   { return phase; }
    public double getCenterHeadingDeg() { return Math.toDegrees(centerHeadingRad); }

    /**
     * Call on your align button press (edge-detected).
     * Computes the heading that points from the bot's current position
     * toward the field center (0,0) and starts spinning toward it.
     */
    public void requestAlign(Wheels wheels) {
        Pose2d pose = wheels.getPose();

        // If we're basically at the center already, "facing outward" is
        // meaningless - just keep the current heading and go straight to
        // limelight aiming.
        if (Math.hypot(pose.position.x, pose.position.y) < 6.0) {
            centerHeadingRad = pose.heading.toDouble();
        } else {
            // Outward: direction from field center THROUGH the bot.
            // (Was: Math.atan2(-pose.position.y, -pose.position.x) for inward.)
            centerHeadingRad = Math.atan2(pose.position.y, pose.position.x);
        }

        phase = Phase.TURN;
        settleTimer.reset();
        rumbled = false;
    }

    public void cancel() { phase = Phase.OFF; }

    /**
     * Call once per loop while isActive(), INSTEAD of wheels.TeleOP_Drive(pad).
     * Rotation only - writes turn power through wheels.driveRaw().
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

        double headingErrDeg = normDeg(Math.toDegrees(
                centerHeadingRad - pose.heading.toDouble()));
        Double tx = tagReader.getBestTx(); // degrees; + = tag right of crosshair

        double turn;
        if (phase == Phase.TURN) {
            // Spin in place to face the middle of the field.
            if (Math.abs(headingErrDeg) <= HEADING_TOL_DEG) {
                phase = Phase.LIMELIGHT;
                settleTimer.reset();
                turn = 0.0;
            } else {
                // mixer turn+ = clockwise, heading is CCW-positive
                turn = -withFloor(TURN_GAIN * headingErrDeg, headingErrDeg, HEADING_TOL_DEG);
            }
        } else {
            // LIMELIGHT / DONE: the camera owns heading.
            if (tx != null) {
                double aimErr = tx + AIM_OFFSET_DEG;
                if (Math.abs(aimErr) <= AIM_TOL_DEG) {
                    turn = 0.0; // don't fight the camera while settled
                    if (settleTimer.seconds() >= AIM_SETTLE_SEC) {
                        if (phase == Phase.LIMELIGHT) phase = Phase.DONE;
                        if (!rumbled) { rumbled = true; pad.rumble(250); }
                    }
                } else {
                    settleTimer.reset();
                    // tag right of crosshair -> rotate CW
                    turn = withFloor(AIM_GAIN * aimErr, aimErr, AIM_TOL_DEG);
                }
            } else {
                // No tag in view right now: hold the center-facing heading.
                if (Math.abs(headingErrDeg) <= HEADING_TOL_DEG) {
                    turn = 0.0;
                } else {
                    turn = -withFloor(TURN_GAIN * headingErrDeg, headingErrDeg, HEADING_TOL_DEG);
                }
            }
        }

        // Rotation only: fwd = right = 0. Pure spin.
        double fl =  turn;
        double fr = -turn;
        double bl =  turn;
        double br = -turn;
        double peak = Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br)));
        double scale = 1.0 / Math.max(1.0, peak);
        wheels.driveRaw(fl * scale, fr * scale, bl * scale, br * scale);

        lastHeadingErrDeg = headingErrDeg;
        lastTx = tx;
    }

    public void addTelemetry(Telemetry t) {
        if (phase == Phase.OFF) return;
        t.addData("Align phase", phase);
        t.addData("Face-center hdg", "%.1f deg", getCenterHeadingDeg());
        t.addData("Align hdg err", "%.1f deg", lastHeadingErrDeg);
        t.addData("Align tx", lastTx == null ? "none" : String.format("%.1f deg", lastTx));
    }

    /**
     * P control with a power floor. A pure P controller gets too weak to
     * overcome static friction as it closes on the tolerance - without a
     * floor the bot stalls a few degrees out and never finishes.
     * Inside the tolerance the output is exactly 0 (settled).
     */
    private double withFloor(double raw, double errDeg, double tolDeg) {
        double capped = limit(raw, MAX_TURN);
        if (Math.abs(capped) < MIN_TURN) {
            return Math.signum(errDeg) * MIN_TURN * (Math.signum(raw) == Math.signum(errDeg) ? 1 : -1);
        }
        return capped;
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