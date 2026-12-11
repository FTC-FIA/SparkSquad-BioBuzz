package org.firstinspires.ftc.teamcode.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.base.GreenBotBaseOpMode;
import org.firstinspires.ftc.teamcode.robot.Aimer;
import org.firstinspires.ftc.teamcode.robot.Launcher;


/**
 * Playoff version of S1270_G270_S1_S2_PR: stays on our side of the field so we don't run into
 * our partner.
 *
 *   1. Shoot the preloads from the start.
 *   2. Scoop pollen from the garden.
 *   3. Back to the start spot. If the hive is still up, shoot again.
 *   4. Park right, whether or not we took the second shot.
 *
 * Setup: robot at START1 facing 270, turret turned to its auton start position (90 degrees to
 * the side, Aimer.TURRET_AUTON_START_TICKS). Press INIT, pick the alliance, check that
 * "Turret ticks" on the Driver Station matches the start position.
 */
@Autonomous(name = "Playoff Auton 1: S1270_G270_S1only_PR", group = "Auton")
public class S1270_G270_S1only_PR extends GreenBotBaseOpMode implements Locations {

    static final double FAST_DRIVE_POWER = 1.0;
    static final double SLOW_DRIVE_POWER = 0.65;
    static final double INTAKE_POWER = 1.0;

    static final double TURRET_TURN_TIMEOUT = 3.0; // seconds
    static final double AIM_TIMEOUT = 1.0;          // seconds, for every aimFor() below
    static final double LAUNCHER_TIMEOUT = 2.0;   // seconds

    @Override
    public void runOpMode() {
        config();
        drive.setUsePid(true);

        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, START1_X, START1_Y,
                AngleUnit.DEGREES, START1_270_HEADING));

        // The turret starts turned to the side, not facing forward. Tell the aimer where it is
        // so ticks, soft limits and turnTurretTo() all count from straight forward.
        aimer.setTurretTicks(Aimer.TURRET_AUTON_START_TICKS);

        // Pick the alliance during INIT; the LEDs show the alliance color until START.
        while (opModeInInit()) {
            selectAlliance();
            drive.showPose();
            if (Aimer.TURRET_AUTON_START_TICKS == 0) {
                telemetry.addLine("WARNING: Aimer.TURRET_AUTON_START_TICKS not set yet");
            }
            telemetry.addData("Turret ticks", "%d   (start position should be %d)",
                    aimer.getTurretTicks(), Aimer.TURRET_AUTON_START_TICKS);
            telemetry.update();
        }

        waitForStart();

        wedgeServo.setPosition(WEDGE_UP);
        aimer.start();

        launcher.setTargetVelocity(Launcher.SHOOT_VELOCITY);

        // 1. Shoot the preloads. The turret already starts pointed toward the hive (the robot
        // starts sideways), so go straight to auto-aim. Shoot even if aiming fails: the turret
        // is probably close enough.
        aimFor(AIM_TIMEOUT);
        shoot(LAUNCHER_TIMEOUT);

        // 2. Scoop the garden, intake running.
        intake.setPower(INTAKE_POWER);
        drive.driveTo(GARDEN_START_X_270, GARDEN_START_Y_270, GARDEN_START_HEADING_270, FAST_DRIVE_POWER);
        drive.showPose();

        // scoop!
        drive.driveTo(GARDEN_END_X_270, GARDEN_END_Y_270, GARDEN_END_HEADING_270, SLOW_DRIVE_POWER, 0.5, 1.5 );
        drive.showPose();

        drive.driveTo(GARDEN_STRAFE_X, GARDEN_STRAFE_Y, GARDEN_STRAFE_H, SLOW_DRIVE_POWER, 0.5, 3.0 );
        drive.showPose();

        drive.driveTo(GARDEN_END_X_270, GARDEN_END_Y_270, GARDEN_END_HEADING_270, SLOW_DRIVE_POWER, 0.5, 1.5 );
        drive.showPose();

        // 3. Back to the start spot to shoot again.
        drive.driveTo(START1_270_X, START1_270_Y, START1_270_HEADING, FAST_DRIVE_POWER);
        drive.showPose();

        // Only if the hive is still up: if it has tipped, there are no tags to aim at, so
        // aimFor() gives up after AIM_TIMEOUT. The turret is still pointed where it was for the
        // first shot, so that's normally plenty; raise AIM_TIMEOUT if it skips shots with the
        // hive clearly up.
        if (aimFor(AIM_TIMEOUT)) {
            shoot(LAUNCHER_TIMEOUT);
        }

        // 4. Park right, whether or not we took the second shot.
        intake.setPower(0);
        drive.driveTo(POST_SHOOT1_X, POST_SHOOT1_Y, POST_SHOOT1_HEADING, FAST_DRIVE_POWER);
        drive.driveTo(PARK_RIGHT_START_X, PARK_RIGHT_START_Y, PARK_RIGHT_START_HEADING, FAST_DRIVE_POWER);
        drive.driveTo(PARK_RIGHT_END_X, PARK_RIGHT_END_Y, PARK_RIGHT_END_HEADING, FAST_DRIVE_POWER);

        // Leave the turret facing straight forward: TeleOp zeroes the turret wherever it is.
        turnTurretTo(0, TURRET_TURN_TIMEOUT);
        sleep(1000);

        drive.showPose();
        sleep(3000); // keep the final pose on the Driver Station for a few seconds
    }
}
