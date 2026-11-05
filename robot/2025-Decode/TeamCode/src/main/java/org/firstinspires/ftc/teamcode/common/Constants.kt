package org.firstinspires.ftc.teamcode.common

import com.bylazar.configurables.annotations.Configurable
import org.firstinspires.ftc.teamcode.common.subsystems.Limelight

/***
 * Constants class to store all the constants for the robot,
 * everything should be in meters, or ticks if specified
 */
object Constants {

    val targetUpdateFrequency: Double = 100.0;

    // in mm for pinpoint
    const val xPodOffset = 91.0         //69.334 // 96.0 // 69.334
    const val yPodOffset = -133.517 // -136.0  //-136.204

    @Configurable
    object ShooterConstants {
        // 3500 RPM halfway
        // 4500 RPM from middle of field
        val ticksPerRot = 28.0 //145.1 // GoBuilda YellowJacket 6000 RPM

        val gearRatio = 2.4

        val hoodFullUp: Double = 0.05
        val hoodFullDown: Double = 0.75

        // in seconds
        val moveWhileShootingLookAhead = 0.25;

        var idleRPM: Double = 5000.0
    }

    @Configurable
    object IntakeConstants {
        val targetRPM = 2000;
        val ticksPerRot = 28.0; // GoBuilda YellowJacket 6000 RPM
    }

    @Configurable
    object FieldConstants {
        // Goal position for the red goal (converted to blue in shooter
        val goalX = -69 / 39.37
        val goalY = 69 / 39.37
    }

}
