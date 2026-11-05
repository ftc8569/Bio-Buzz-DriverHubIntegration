package xyz.prorickey.meepmeep;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

public class RedObservationHumanPlayer {
    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(800);

        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                // Set bot constraints: maxVel, maxAccel, maxAngVel, maxAngAccel, track width
                .setConstraints(60, 60, Math.toRadians(180), Math.toRadians(180), 15)
                .build();

        myBot.runAction(myBot.getDrive().actionBuilder(new Pose2d(12, -62, Math.toRadians(90)))

                .strafeToSplineHeading(new Vector2d(4, -30), Math.toRadians(270)) // Place starting specimen
                .strafeTo(new Vector2d(36,-46))
                .strafeTo(new Vector2d(36,-12)) //go high
                .strafeToSplineHeading(new Vector2d(44,-12),Math.toRadians(90)) //align with first free
                .strafeTo(new Vector2d(44,-58)) //place first free
                .strafeTo(new Vector2d(44,-12)) //go high
                .strafeTo(new Vector2d(54,-12)) //align with second free
                .strafeTo(new Vector2d(54,-56)) //place second free
                .strafeTo(new Vector2d(54,-12)) //go high
                .strafeTo(new Vector2d(63,-12)) //align with third free
                .strafeTo(new Vector2d(63,-54)) //place third free


                .build());

        meepMeep.setBackground(MeepMeep.Background.FIELD_INTO_THE_DEEP_OFFICIAL)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .start();
    }
}