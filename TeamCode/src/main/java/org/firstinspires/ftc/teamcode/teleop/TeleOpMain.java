package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.base.GreenBotBaseOpMode;
import org.firstinspires.ftc.teamcode.robot.Launcher;

/**
 * The TeleOp itself. It doesn't show up on the Driver Station on its own: drivers pick
 * "TeleOp Red" or "TeleOp Blue" (TeleOpRed / TeleOpBlue), which only say which alliance it is.
 */
public abstract class TeleOpMain extends GreenBotBaseOpMode {

    /** True for the blue alliance, false for red. Decides which hive tags the aimer looks for. */
    protected abstract boolean onBlueAlliance();

    private final double LAUNCHER_VELOCITY_STEP = 10;

    private final double INTAKE_POWER = 1.0;
    private final double FEEDER_POWER = 1.0;
    private final double FEEDER_MIN_POWER = 0.0;

    private final double DEFAULT_SPEED_FACTOR = 0.75;
    private final double SPEED_INCREMENT = 0.05;
    private final double MIN_SPEED_FACTOR = 0.2;   // lowest d-pad speed, so the robot can't get stuck at 0
    private final double MAX_SPEED_FACTOR = 1.0;
    private double speedFactor = DEFAULT_SPEED_FACTOR;

    private final double TURRET_NUDGE_POWER = 0.25;
    private final double TURRET_ALIGN_POWER = 0.15;     // slower d-pad nudge while holding Guide
    private final double TURRET_ZERO_HOLD_TIME = 0.5;   // s Guide must be held before release zeroes

    private boolean intakeOn = true;
    private boolean intakeReversed = false;
    private double feederLatchedPower = 0.0;           // driver 2 B / X / A; stays until changed
    private boolean aligningTurret = false;            // driver 2 is holding Guide
    private final ElapsedTime alignTimer = new ElapsedTime();

    @Override
    public void runOpMode() { // when driver hits INIT
        config();

        // Auton ends with the turret facing straight forward, so that position becomes 0.
        // If it isn't lined up, driver 2 can re-zero it during the match (hold Guide, see below).
        aimer.resetTurretEncoder();

        // The alliance comes from which TeleOp was picked; the LEDs show it until START.
        aimer.setBlueAlliance(onBlueAlliance());
        showAllianceLights();
        while (opModeInInit()) {
            telemetry.addData("Alliance", aimer.isBlueAlliance() ? "BLUE" : "RED");
            helpMenu();
            telemetry.update();

            // A press stays "was pressed" until it's checked, so throw away any presses of
            // driver 2's feeder buttons during INIT -- they'd start the feeder at START.
            gamepad2.aWasPressed();
            gamepad2.bWasPressed();
            gamepad2.xWasPressed();
        }

        waitForStart();
        wedgeServo.setPosition(WEDGE_UP);
        aimer.start();
        launcher.setTargetVelocity(Launcher.SHOOT_VELOCITY);
        feeder.setPower(FEEDER_MIN_POWER);

        while (opModeIsActive()) {
            /////////////////////////
            // handle driving - driver 1
            /////////////////////////

            if (gamepad1.dpadLeftWasPressed()) {
                speedFactor -= SPEED_INCREMENT;
            }
            if (gamepad1.dpadRightWasPressed()) {
                speedFactor += SPEED_INCREMENT;
            }

            // Keep the speed between MIN_SPEED_FACTOR and MAX_SPEED_FACTOR.
            speedFactor = Math.min(speedFactor, MAX_SPEED_FACTOR);
            speedFactor = Math.max(speedFactor, MIN_SPEED_FACTOR);

            double forward = -gamepad1.left_stick_y * speedFactor;
            double strafe = gamepad1.left_stick_x * speedFactor;
            double turn = -gamepad1.right_stick_x * speedFactor;
            drive.drive(forward, strafe, turn);

            /////////////////////////
            // handle intake - driver 1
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
            // driver intake burst
            /////////////////////////
//            if (gamepad1.y) {
//                feeder.setPower(FEEDER_POWER);
//            } else {
//                feeder.setPower(FEEDER_MIN_POWER);
//            }

            /////////////////////////
            // handle wedge - driver 1
            /////////////////////////
            if (gamepad1.dpadUpWasPressed()) {
                wedgeServo.setPosition(WEDGE_UP);
            }
            if (gamepad1.dpadDownWasPressed()) {
                wedgeServo.setPosition(WEDGE_DOWN);
            }

            /////////////////////////
            // handle feeder - driver 2
            // B forward, X reverse, A off: each stays on until another is pressed.
            // Holding a bumper overrides that while it's held; letting go goes back to it.
            /////////////////////////
            if (gamepad2.bWasPressed()) {
                feederLatchedPower = FEEDER_POWER;
            } else if (gamepad2.xWasPressed()) {
                feederLatchedPower = -FEEDER_POWER;
            } else if (gamepad2.aWasPressed()) {
                feederLatchedPower = FEEDER_MIN_POWER;
            }

            if (gamepad2.left_bumper) {
                feeder.setPower(FEEDER_POWER);
            } else if (gamepad2.right_bumper) {
                feeder.setPower(-FEEDER_POWER);
            } else {
                feeder.setPower(feederLatchedPower);
            }

            /////////////////////////
            // jam protection - intake and feeder
            // Backs a motor out if it stalls. If it keeps stalling, it gives up and leaves that
            // motor off until the driver turns it off and on again.
            /////////////////////////
            updateMechanisms();
            if (intake.isJammed()) {
                telemetry.addLine("INTAKE JAMMED - clear it, then L bumper off and on to retry");
            }
            if (feeder.isJammed()) {
                telemetry.addLine("FEEDER JAMMED - clear it, then let go of the bumper (or A, then B/X) to retry");
            }

            /////////////////////////
            // handle turret - driver 2
            // D-pad L/R nudges (within the soft limits) and overrides auto-aim.
            // Hold Y to auto-aim at the hive.
            //
            // Re-zeroing: hold Guide (the center button) and use d-pad L/R to line the turret
            // up facing straight forward -- this nudge IGNORES the soft limits, since they're
            // wrong if the zero is. Release Guide and that position becomes forward (0). Guide
            // has to be held at least TURRET_ZERO_HOLD_TIME, so a quick bump does nothing.
            /////////////////////////
            aimer.update();
            if (gamepad2.guide) {
                if (!aligningTurret) {
                    aligningTurret = true;
                    alignTimer.reset();
                }
                if (gamepad2.dpad_left || gamepad2.dpad_right) {
                    aimer.nudgeTurret(gamepad2.dpad_right ? TURRET_ALIGN_POWER : -TURRET_ALIGN_POWER);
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
            } else if (gamepad2.dpad_left || gamepad2.dpad_right) {
                aimer.moveTurret(gamepad2.dpad_right ? TURRET_NUDGE_POWER : -TURRET_NUDGE_POWER);
            } else if (gamepad2.y) {
                aimer.aim();
            } else {
                aimer.stopTurret();
            }

            /////////////////////////
            // handle launcher - driver 2
            // (runs continuously)
            /////////////////////////
            if (gamepad2.dpadUpWasPressed()) {
                launcher.changeTargetVelocity(LAUNCHER_VELOCITY_STEP);
            }
            if (gamepad2.dpadDownWasPressed()) {
                launcher.changeTargetVelocity(-LAUNCHER_VELOCITY_STEP);
            }

            /////////////////////////
            // update LEDs
            /////////////////////////
            updateLights();

            /////////////////////////
            // update telemetry
            /////////////////////////
            if (gamepad1.start || gamepad2.start) {
                helpMenu();
            } else if (aligningTurret) {
                telemetry.addLine("TURRET ZERO: d-pad L/R until the turret faces straight forward,");
                telemetry.addLine("then release Guide. (Soft limits are OFF - watch the wires.)");
                telemetry.addData("Turret ticks", aimer.getTurretTicks());
            } else {
                launcher.showStatus();
                aimer.showStatus();
                drive.showPose();
                telemetry.addData("Drive speed", speedFactor);
            }
            telemetry.update();
        }

        drive.stopDriving();
        aimer.stop();
        launcher.stop();
    }

    private void helpMenu() {
        telemetry.addData("Help Menu (this)", "Either Gamepad - Hold Start");
        telemetry.addData("", "");

        telemetry.addData("DRIVER 1", "Controls");
        telemetry.addData("Sticks", "Standard Mecanum");
        telemetry.addData("L Bumper", "Intake ON/OFF (Toggle)");
        telemetry.addData("R Bumper", "Intake Reverse (Toggle)");
        telemetry.addData("DPad Up/Down", "Wedge Up/Down");
        telemetry.addData("DPad L/R", "Drive Speed -/+");
        telemetry.addData("", "");

        telemetry.addData("DRIVER 2", "Controls");
        telemetry.addData("Y (Hold)", "Turret Auto-Aim");
        telemetry.addData("DPad L/R", "Turret L/R");
        telemetry.addData("Guide (Hold)", "Turret zero: DPad L/R to face fwd, release");
        telemetry.addData("L Bumper (Hold)", "Feeder SHOOT");
        telemetry.addData("R Bumper (Hold)", "Feeder REVERSE");
        telemetry.addData("B", "Feeder SHOOT (Keep On)");
        telemetry.addData("X", "Feeder REVERSE (Keep On)");
        telemetry.addData("A", "Feeder OFF");
        telemetry.addData("DPad Up/Down", "Launcher +/-10");
    }
}