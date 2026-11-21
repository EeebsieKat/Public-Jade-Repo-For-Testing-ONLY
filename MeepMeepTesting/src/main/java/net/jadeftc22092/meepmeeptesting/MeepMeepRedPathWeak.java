package net.jadeftc22092.meepmeeptesting;

import com.acmerobotics.roadrunner.geometry.Pose2d;

import org.rowlandhall.meepmeep.MeepMeep;
import org.rowlandhall.meepmeep.roadrunner.DefaultBotBuilder;
import org.rowlandhall.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

import java.awt.Image;
import java.io.File;
import java.io.IOException;

import javax.imageio.ImageIO;

public class MeepMeepRedPathWeak {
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
                .followTrajectorySequence(drive -> drive.trajectorySequenceBuilder(new Pose2d(-60, -10, Math.toRadians(0)))
                        .strafeLeft(13)
                        .turn(Math.toRadians(-25))
                        .waitSeconds(8)
                        .forward(20)
                        .turn(Math.toRadians(-65))
                        .forward(48)
                        .build());


        meepMeep.setBackground(customFieldImg)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .start();
    }
}