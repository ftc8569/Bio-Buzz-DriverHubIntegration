package xyz.prorickey.meepmeep;

import com.acmerobotics.roadrunner.Actions;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

public class RedCycleBasket {
    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(800);

        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                // Set bot constraints: maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(60, 60, Math.toRadians(180), Math.toRadians(180), 15)
                .build();

        myBot.runAction(myBot.getDrive().actionBuilder(new Pose2d(-12, -62, Math.toRadians(90)))

                .strafeTo(new Vector2d(-8, -34)) // Place starting specimen

                .strafeTo(new Vector2d(-48, -40)) // First Free Block
                .strafeToSplineHeading(new Vector2d(-48, -52), Math.toRadians(45)) // Basket

                .strafeToSplineHeading(new Vector2d(-58, -40), Math.toRadians(90)) // Second Free Block
                .strafeToSplineHeading(new Vector2d(-48, -52), Math.toRadians(45)) // Basket

                // I chose the coordinates below intentionally as to not hit the
                // wall with the corner of the robot, be careful
                .strafeToSplineHeading(new Vector2d(-56, -38), Math.toRadians(130)) // Third Free Block
                .strafeToSplineHeading(new Vector2d(-48, -52), Math.toRadians(45)) // Basket

                .strafeToSplineHeading(new Vector2d(38, -62), Math.toRadians(90)) // Park this thang

                .build());

        meepMeep.setBackground(MeepMeep.Background.FIELD_INTO_THE_DEEP_OFFICIAL)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .start();
    }
}
