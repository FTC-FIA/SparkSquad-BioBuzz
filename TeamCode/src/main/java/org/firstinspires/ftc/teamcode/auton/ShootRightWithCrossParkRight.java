package org.firstinspires.ftc.teamcode.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.base.GreenBotBaseOpMode;
import org.firstinspires.ftc.teamcode.robot.Aimer;
import org.firstinspires.ftc.teamcode.robot.Launcher;


/**
 * Setup: robot at START, turret turned to its auton start position (90 degrees to the side,
 * Aimer.TURRET_AUTON_START_TICKS). Press INIT, pick the alliance, check that "Turret ticks" on
 * the Driver Station matches the start position.
 */
@Autonomous(name = "Shoot Right and Left, Park Right", group = "Auton")
public class ShootRightWithCrossParkRight extends GreenBotBaseOpMode implements Locations {

    static final double FAST_DRIVE_POWER = 1.0;
    static final double SLOW_DRIVE_POWER = 0.65;
    static final double INTAKE_POWER = 1.0;

    // Where to point the turret at SHOOT1 before auto-aiming, in ticks from straight forward.
    // 0 = straight forward; change it if the hive isn't in the Limelight's view from there.
    static final int SHOOT1_TURRET_TICKS = 0;

    static final double TURRET_TURN_TIMEOUT = 3.0; // seconds
    static final double AIM_TIMEOUT = 1.0;          // seconds, for every aimFor() below
    static final double LAUNCHER_TIMEOUT = 2.0;   // seconds

    // The fallback shot from SHOOT2 only happens if at least MIN_TIME_LEFT_TO_SHOOT seconds of
    // auton are left, so there's still time to aim, shoot and park afterwards.
    static final double AUTON_TIME = 30.0;              // seconds
    static final double MIN_TIME_LEFT_TO_SHOOT = 8.0;   // seconds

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

        ElapsedTime timer = new ElapsedTime();
        waitForStart();
        timer.reset();

        wedgeServo.setPosition(WEDGE_UP);
        aimer.start();

        launcher.setTargetVelocity(Launcher.SHOOT_VELOCITY);

        // REMOVED for sideways start
        // turnTurretTo(SHOOT1_TURRET_TICKS, TURRET_TURN_TIMEOUT);

        // Shoot even if aiming fails: the turret is probably close enough.
        aimFor(AIM_TIMEOUT);
        shoot(LAUNCHER_TIMEOUT);

        // get ready to scoop, intake running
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

        // drive to shoot1 270
        drive.driveTo(START1_270_X, START1_270_Y, START1_270_HEADING, FAST_DRIVE_POWER);
        drive.showPose();

        // Shoot again from here if we can aim; if not, try from SHOOT2 on the other side.
        if (aimFor(AIM_TIMEOUT)) {
            shoot(LAUNCHER_TIMEOUT);

            drive.driveTo(PASS_START_X, PASS_START_Y, PASS_START_HEADING, FAST_DRIVE_POWER, 0.5, 3.0 );
            drive.showPose();

            drive.driveTo(PASS_END_X, PASS_END_Y, PASS_END_HEADING, FAST_DRIVE_POWER, 0.5, 3.0 );
            drive.showPose();

            drive.driveTo(SHOOT2_X, SHOOT2_Y, SHOOT2_HEADING, FAST_DRIVE_POWER, 0.5, 3.0 );
            drive.showPose();

            //shoot(LAUNCHER_TIMEOUT);

        } else { // drive to the other side and shoot
            drive.driveTo(PASS_START_X, PASS_START_Y, PASS_START_HEADING, FAST_DRIVE_POWER, 0.5, 3.0 );
            drive.showPose();

            drive.driveTo(PASS_END_X, PASS_END_Y, PASS_END_HEADING, FAST_DRIVE_POWER, 0.5, 3.0 );
            drive.showPose();

            drive.driveTo(SHOOT2_X, SHOOT2_Y, SHOOT2_HEADING, FAST_DRIVE_POWER, 0.5, 3.0 );
            turnTurretTo(0, TURRET_TURN_TIMEOUT);
            drive.showPose();

            // Only if there's still time to aim, shoot and park.
            if (AUTON_TIME - timer.seconds() >= MIN_TIME_LEFT_TO_SHOOT) {
                if (aimFor(AIM_TIMEOUT)) {
                    shoot(LAUNCHER_TIMEOUT);
                }
            }
        }
        drive.driveTo(POST_SHOOT2_X, POST_SHOOT2_Y, POST_SHOOT2_HEADING);

        intake.setPower(0);

        // park
        drive.driveTo(PARK_RIGHT_START_X, PARK_RIGHT_START_Y, PARK_RIGHT_START_HEADING, FAST_DRIVE_POWER);
        drive.driveTo(PARK_RIGHT_END_X, PARK_RIGHT_END_Y, PARK_RIGHT_END_HEADING, FAST_DRIVE_POWER);

        // Leave the turret facing straight forward: TeleOp zeroes the turret wherever it is.
        turnTurretTo(0, TURRET_TURN_TIMEOUT);
        sleep(1000);

        drive.showPose();
        sleep(3000); // don't need this prolly
    }
}
