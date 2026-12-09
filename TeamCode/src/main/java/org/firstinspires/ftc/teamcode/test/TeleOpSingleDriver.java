package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.base.GreenBotBaseOpMode;
import org.firstinspires.ftc.teamcode.robot.Launcher;

/**
 * TeleOp for one driver, on gamepad 1. Same drive, intake and wedge controls as driver 1 in the
 * main TeleOp, plus the turret and feeder:
 *
 *   INIT        X = BLUE alliance, B = RED (decides which hive tags auto-aim looks for)
 *
 *   Sticks      drive (standard mecanum, fixed speed)
 *   L bumper    intake on/off (toggle)
 *   R bumper    intake reverse (toggle)
 *   D-pad U/D   wedge up/down
 *   D-pad L/R   turret left/right (overrides auto-aim)
 *   Y (hold)    turret auto-aim
 *   Guide       hold + d-pad L/R to line the turret up straight forward, release to re-zero
 *   B           feeder forward (stays on)
 *   X           feeder reverse (stays on)
 *   A           feeder off
 *   Start       help
 *
 * The launcher runs at Launcher.SHOOT_VELOCITY the whole time. The turret's position at INIT
 * counts as straight forward, so line it up before pressing INIT (or re-zero with Guide).
 */
@TeleOp(name = "TeleOp Single Driver", group = "Test")
public class TeleOpSingleDriver extends GreenBotBaseOpMode {

    private final double DRIVE_SPEED = 0.75;            // same as the main TeleOp's default

    private final double INTAKE_POWER = 1.0;
    private final double FEEDER_POWER = 1.0;

    private final double TURRET_NUDGE_POWER = 0.25;
    private final double TURRET_ALIGN_POWER = 0.15;     // slower d-pad nudge while holding Guide
    private final double TURRET_ZERO_HOLD_TIME = 0.5;   // s Guide must be held before release zeroes

    private boolean intakeOn = true;
    private boolean intakeReversed = false;
    private double feederPower = 0.0;                   // B / X / A set this; it stays until changed
    private boolean aligningTurret = false;             // holding Guide
    private final ElapsedTime alignTimer = new ElapsedTime();

    @Override
    public void runOpMode() { // when driver hits INIT
        config();

        // Whatever way the turret faces now counts as straight forward.
        aimer.resetTurretEncoder();

        // Pick the alliance during INIT; the LEDs show the alliance color until START.
        while (opModeInInit()) {
            selectAlliance();
            helpMenu();
            telemetry.update();

            // X and B pick the alliance here, but they also run the feeder after START. A press
            // stays "was pressed" until it's checked, so check (and throw away) them now --
            // otherwise picking RED with B would start the feeder the moment START is pressed.
            gamepad1.xWasPressed();
            gamepad1.bWasPressed();
        }

        waitForStart();
        wedgeServo.setPosition(WEDGE_UP);
        aimer.start();
        launcher.setTargetVelocity(Launcher.SHOOT_VELOCITY);

        while (opModeIsActive()) {
            /////////////////////////
            // handle driving
            /////////////////////////
            double forward = -gamepad1.left_stick_y * DRIVE_SPEED;
            double strafe = gamepad1.left_stick_x * DRIVE_SPEED;
            double turn = -gamepad1.right_stick_x * DRIVE_SPEED;
            drive.drive(forward, strafe, turn);

            /////////////////////////
            // handle intake
            /////////////////////////
            if (gamepad1.leftBumperWasPressed()) {
                intakeOn = !intakeOn;
            }
            if (gamepad1.rightBumperWasPressed()) {
                intakeReversed = !intakeReversed;
            }
            double intakePower;
            intakePower = intakeOn ? INTAKE_POWER : 0.0;
            intakePower = intakeReversed ? -intakePower : intakePower;
            intake.setPower(intakePower);

            /////////////////////////
            // handle wedge
            /////////////////////////
            if (gamepad1.dpadUpWasPressed()) {
                wedgeServo.setPosition(WEDGE_UP);
            }
            if (gamepad1.dpadDownWasPressed()) {
                wedgeServo.setPosition(WEDGE_DOWN);
            }

            /////////////////////////
            // handle feeder: B forward, X reverse, A off -- each stays until another is pressed
            /////////////////////////
            if (gamepad1.bWasPressed()) {
                feederPower = FEEDER_POWER;
            } else if (gamepad1.xWasPressed()) {
                feederPower = -FEEDER_POWER;
            } else if (gamepad1.aWasPressed()) {
                feederPower = 0.0;
            }
            feeder.setPower(feederPower);

            /////////////////////////
            // jam protection - intake and feeder
            // Backs a motor out if it stalls. If it keeps stalling, it gives up and leaves that
            // motor off until it's turned off and on again.
            /////////////////////////
            updateMechanisms();
            if (intake.isJammed()) {
                telemetry.addLine("INTAKE JAMMED - clear it, then L bumper off and on to retry");
            }
            if (feeder.isJammed()) {
                telemetry.addLine("FEEDER JAMMED - clear it, then A, then B or X to retry");
            }

            /////////////////////////
            // handle turret
            // D-pad L/R nudges (within the soft limits) and overrides auto-aim.
            // Hold Y to auto-aim at the hive.
            //
            // Re-zeroing: hold Guide (the center button) and use d-pad L/R to line the turret
            // up facing straight forward -- this nudge IGNORES the soft limits, since they're
            // wrong if the zero is. Release Guide and that position becomes forward (0). Guide
            // has to be held at least TURRET_ZERO_HOLD_TIME, so a quick bump does nothing.
            /////////////////////////
            aimer.update();
            if (gamepad1.guide) {
                if (!aligningTurret) {
                    aligningTurret = true;
                    alignTimer.reset();
                }
                if (gamepad1.dpad_left || gamepad1.dpad_right) {
                    aimer.nudgeTurret(gamepad1.dpad_right ? TURRET_ALIGN_POWER : -TURRET_ALIGN_POWER);
                } else {
                    aimer.stopTurret();
                }
            } else if (aligningTurret) {
                // Guide just released
                aligningTurret = false;
                aimer.stopTurret();
                if (alignTimer.seconds() >= TURRET_ZERO_HOLD_TIME) {
                    aimer.resetTurretEncoder();
                }
            } else if (gamepad1.dpad_left || gamepad1.dpad_right) {
                aimer.moveTurret(gamepad1.dpad_right ? TURRET_NUDGE_POWER : -TURRET_NUDGE_POWER);
            } else if (gamepad1.y) {
                aimer.aim();
            } else {
                aimer.stopTurret();
            }

            /////////////////////////
            // update LEDs
            /////////////////////////
            updateLights();

            /////////////////////////
            // update telemetry
            /////////////////////////
            if (gamepad1.start) {
                helpMenu();
            } else if (aligningTurret) {
                telemetry.addLine("TURRET ZERO: d-pad L/R until the turret faces straight forward,");
                telemetry.addLine("then release Guide. (Soft limits are OFF - watch the wires.)");
                telemetry.addData("Turret ticks", aimer.getTurretTicks());
            } else {
                launcher.showStatus();
                aimer.showStatus();
                drive.showPose();
            }
            telemetry.update();
        }

        drive.stopDriving();
        aimer.stop();
        launcher.stop();
    }

    private void helpMenu() {
        telemetry.addData("Help Menu (this)", "Hold Start");
        telemetry.addData("", "");
        telemetry.addData("Sticks", "Standard Mecanum");
        telemetry.addData("L Bumper", "Intake ON/OFF (Toggle)");
        telemetry.addData("R Bumper", "Intake Reverse (Toggle)");
        telemetry.addData("DPad Up/Down", "Wedge Up/Down");
        telemetry.addData("DPad L/R", "Turret L/R");
        telemetry.addData("Y (Hold)", "Turret Auto-Aim");
        telemetry.addData("Guide (Hold)", "Turret zero: DPad L/R to face fwd, release");
        telemetry.addData("B", "Feeder FORWARD (Keep On)");
        telemetry.addData("X", "Feeder REVERSE (Keep On)");
        telemetry.addData("A", "Feeder OFF");
    }
}
