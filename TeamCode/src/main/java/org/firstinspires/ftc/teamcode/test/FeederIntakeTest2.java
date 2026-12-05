/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */


package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.base.GreenBotBaseOpMode;

@TeleOp(name = "Feeder + Intake Test 2", group = "Test")
public class FeederIntakeTest2 extends GreenBotBaseOpMode {

    private static final double FEEDER_HIGH_POWER = 1.0;
    private static final double FEEDER_LOW_POWER_START = 0.7;
    private static final double FEEDER_LOW_POWER_INCREMENT = 0.05;
    private static double feederLowPower = FEEDER_LOW_POWER_START;
    private static double feederPower = FEEDER_LOW_POWER_START;
    private static boolean feederIsLowPower = false;

    private static boolean feederOn = false;
    private static boolean feederReversed = false;

    private static final double INTAKE_POWER = 1.0;
    private static boolean intakeOn = false;
    private static boolean intakeReversed = false;

    private static final double LAUNCHER_VELOCITY = 1140;
    private static boolean launcherOn = false;

    // Picked during INIT. false (default): raw motors, no jam protection -- for measuring the
    // currents to pick jamCurrent. true: the intake and feeder are jam-protected, exactly as in
    // TeleOp and the autons -- for testing the protection once jamCurrent is set.
    private boolean jamProtection = false;

    @Override
    public void runOpMode() {
        config();

        while(opModeInInit()) {
            if (gamepad1.dpad_up) jamProtection = true;
            if (gamepad1.dpad_down) jamProtection = false;
            telemetry.addData("Mode", "%s   (D-pad up = PROTECTED, down = RAW)",
                    jamProtection ? "PROTECTED (jam protection on)" : "RAW (no jam protection)");
            if (jamProtection) {
                telemetry.addData("Intake jamCurrent", "%.0f mA", intake.jamCurrent);
                telemetry.addData("Feeder jamCurrent", "%.0f mA", feeder.jamCurrent);
            }
            telemetry.addLine();
            telemetry.addData("Feeder fwd", "B");
            telemetry.addData("Feeder rev", "X");
            telemetry.addData("Feeder stop", "A");
            telemetry.addData("Feeder low power toggle", "Y   (D-pad L/R to adjust)");
            telemetry.addData("Shooter toggle", "Left Bumper");
            telemetry.addData("Intake toggle", "Right Bumper");
            telemetry.update();
        }
        waitForStart();

        while (opModeIsActive()) {

            if (gamepad1.dpadRightWasPressed()) {
                feederLowPower += FEEDER_LOW_POWER_INCREMENT;
            }
            if (gamepad1.dpadLeftWasPressed()) {
                feederLowPower -= FEEDER_LOW_POWER_INCREMENT;
            }
            feederLowPower = Math.min(1.0, Math.max(0.0, feederLowPower));

            if (gamepad1.yWasPressed()) {
                feederIsLowPower = !feederIsLowPower;
            }
            feederPower = feederIsLowPower ? feederLowPower : FEEDER_HIGH_POWER;

            if (gamepad1.leftBumperWasPressed()) {
                launcherOn = !launcherOn;
            }
            if (gamepad1.rightBumperWasPressed()) {
                intakeOn = !intakeOn;
            }
            if (gamepad1.bWasPressed()) {
                feederReversed = false;
                feederOn = true;
            }
            if (gamepad1.xWasPressed()) {
                feederReversed = true;
                feederOn = true;
            }
            if (gamepad1.aWasPressed()) {
                feederReversed = false;
                feederOn = false;
            }

            launcher.setTargetVelocity(launcherOn ? LAUNCHER_VELOCITY : 0.0);
            feeder.setPower(feederOn ? (feederReversed ? -1 : 1) * feederPower : 0.0);
            intake.setPower(intakeOn ? INTAKE_POWER : 0.0);

            if (jamProtection) {
                // Same as TeleOp: checks both currents, backs out of jams, and adds an Intake
                // and a Feeder line (state, power, current, jams) to telemetry.
                updateMechanisms();
                if (intake.isJammed()) {
                    telemetry.addLine("INTAKE JAMMED - clear it, then R bumper off and on to retry");
                }
                if (feeder.isJammed()) {
                    telemetry.addLine("FEEDER JAMMED - clear it, then A, then B or X to retry");
                }
                telemetry.addData("jamCurrent", "intake %.0f mA   feeder %.0f mA",
                        intake.jamCurrent, feeder.jamCurrent);
            }

            telemetry.addData("Mode", jamProtection ? "PROTECTED" : "RAW");
            telemetry.addData("Feeder low power setting", feederLowPower);
            telemetry.addData("Feeder power", feederMotor.getPower());
            telemetry.addData("Feeder reversed", feederReversed);
            telemetry.addData("Intake on", intakeOn);
            if (!jamProtection) {
                // Raw readings, for picking jamCurrent. (In PROTECTED mode the Intake and Feeder
                // lines above show the current, so skip these extra hub reads.)
                telemetry.addData("Intake current alert", intakeMotor.isOverCurrent());
                telemetry.addData("Intake current level", intakeMotor.getCurrent(CurrentUnit.MILLIAMPS));
                telemetry.addData("Intake current alert threshold", intakeMotor.getCurrentAlert(CurrentUnit.MILLIAMPS));
                telemetry.addData("Feeder current level", feederMotor.getCurrent(CurrentUnit.MILLIAMPS));
            }
            telemetry.addData("Launcher Velocity", launcher.getVelocity());
            telemetry.update();
        }
    }
}
