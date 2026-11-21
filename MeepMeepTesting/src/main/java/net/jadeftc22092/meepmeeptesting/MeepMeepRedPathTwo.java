package net.jadeftc22092.meepmeeptesting;

import com.acmerobotics.roadrunner.geometry.Pose2d;

import org.rowlandhall.meepmeep.MeepMeep;
import org.rowlandhall.meepmeep.roadrunner.DefaultBotBuilder;
import org.rowlandhall.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

import java.awt.Image;
import java.io.File;
import java.io.IOException;

import javax.imageio.ImageIO;

public class MeepMeepRedPathTwo {
    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(800);

        Image customFieldImg = null;
        try {
            customFieldImg = ImageIO.read(new File("MeepMeepTesting/src/main/java/net/jadeftc22092/meepmeeptesting/images/meepmeep-biobuzz-field.png"));
        } catch (IOException e) {
            e.printStackTrace();
        }

        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                // Set bot constraints: maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(60, 60, Math.toRadians(180), Math.toRadians(180), 14)
                .followTrajectorySequence(drive -> drive.trajectorySequenceBuilder(new Pose2d(60, -12, Math.toRadians(180)))
                        .forward(3)
                        .strafeLeft(15)
                        .turn(Math.toRadians(-25))
                        .waitSeconds(3)
                        .turn(Math.toRadians(25))
                        .strafeLeft(7)
                        .turn(Math.toRadians(180))
                        .strafeRight(26)
                        .forward(5)
                        .waitSeconds(2)
                        .back(5)
                        .strafeLeft(12)
                        .turn(Math.toRadians(90))
                        .strafeLeft(100)
                        .forward(36)
                        .turn(Math.toRadians(-90))
                        .back(14)
                        // Second shot
                        .strafeLeft(15)
                        .turn(Math.toRadians(-25))
                        .waitSeconds(2)
                        .turn(Math.toRadians(25))
                        .forward(10)
                        .strafeRight(60)
                        .build());


        meepMeep.setBackground(customFieldImg)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .start();
    }
}