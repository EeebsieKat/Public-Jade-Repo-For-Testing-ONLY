package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;

@Config
public final class FieldModel {
    // Tune these live from FTC Dashboard. Verify signs against the field overlay first.
    // Headings point INWARD (toward field center) instead of outward.
    public static double q1X = 48,  q1Y = 48,  q1HeadingDeg = -135;   // +x, +y: faces center
    public static double q2X = -48, q2Y = 48,  q2HeadingDeg = -45;    // -x, +y: faces center
    public static double q3X = -48, q3Y = -48, q3HeadingDeg = 45;      // -x, -y: faces center
    public static double q4X = 48,  q4Y = -48,  q4HeadingDeg = 135;     // +x, -y: faces center

    public static int quadrantOf(Pose2d pose) {
        if (pose.position.x >= 0) return pose.position.y >= 0 ? 1 : 4;
        return pose.position.y >= 0 ? 2 : 3;
    }

    public static Pose2d targetForQuadrant(int q) {
        switch (q) {
            case 1:  return new Pose2d(q1X, q1Y, Math.toRadians(q1HeadingDeg));
            case 2:  return new Pose2d(q2X, q2Y, Math.toRadians(q2HeadingDeg));
            case 3:  return new Pose2d(q3X, q3Y, Math.toRadians(q3HeadingDeg));
            default: return new Pose2d(q4X, q4Y, Math.toRadians(q4HeadingDeg));
        }
    }
}