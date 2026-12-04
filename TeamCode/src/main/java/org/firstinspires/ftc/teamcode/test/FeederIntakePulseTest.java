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

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.base.GreenBotBaseOpMode;
@Disabled
@TeleOp(name = "Feeder + Intake Pulse Test", group = "Test")
public class FeederIntakePulseTest extends GreenBotBaseOpMode {

    private static final double FEEDER_HIGH_POWER = 1.0;
    private static final double FEEDER_LOW_POWER_START = 0.3;
    private static final double FEEDER_LOW_POWER_INCREMENT = 0.05;
    private static double feederLowPower = FEEDER_LOW_POWER_START;
    private static double feederPower = feederLowPower;
    private static boolean feederReversed = false;

    private static final double PULSE_DURATION_START = 0.5;
    private static final double PULSE_DURATION_INCREMENT = 0.1;
    private static double pulseDuration = PULSE_DURATION_START;

    private static final double INTAKE_POWER = 1.0;

    private static final double LAUNCHER_VELOCITY = 1140;
    private static boolean launcherOn = false;

    private boolean intakeOn = true;
    private boolean intakeReversed = false;

    private ElapsedTime feederPulseTimer = new ElapsedTime();
    private ElapsedTime intakePulseTimer = new ElapsedTime();

    @Override
    public void runOpMode() {

        config();

        waitForStart();

        while (opModeIsActive()) {

            launcher.setTargetVelocity(LAUNCHER_VELOCITY);

            if (gamepad1.dpadRightWasPressed()) {
                feederLowPower += FEEDER_LOW_POWER_INCREMENT;
            }
            if (gamepad1.dpadLeftWasPressed()) {
                feederLowPower -= FEEDER_LOW_POWER_INCREMENT;
            }
            feederLowPower = Math.min(1.0, Math.max(0.0, feederLowPower));

            if (gamepad1.dpadUpWasPressed()) {
                pulseDuration += PULSE_DURATION_INCREMENT;
            }
            if (gamepad1.dpadDownWasPressed()) {
                pulseDuration -= PULSE_DURATION_INCREMENT;
            }
            pulseDuration = Math.max(0.1, pulseDuration);

            if (gamepad1.right_bumper) { // SHOOT MODE
                feederPower = launcher.isAtSpeed() ? FEEDER_HIGH_POWER : feederLowPower;
                telemetry.addData("Mode", "SHOOT");
            } else { // INTAKE MODE
                launcher.setTargetVelocity(0.0);
                feederPower = feederLowPower;
                telemetry.addData("Mode", "INTAKE");
            }

            if (feederPulseTimer.seconds() > pulseDuration) {
                feederReversed = !feederReversed;
                feederPulseTimer.reset();
            }

            if (intakeOn && (intakePulseTimer.seconds() > pulseDuration * 17 / 13) ||
                    !intakeOn && (intakePulseTimer.seconds() > pulseDuration / 7)) {
                intakeOn = !intakeOn;
                intakePulseTimer.reset();
            }

            feeder.setPower(feederReversed ? -feederPower : feederPower);
            intake.setPower(intakeOn ? INTAKE_POWER : 0.0);

            telemetry.addData("Feeder power", feederPower);
            telemetry.addData("Pulse duration", pulseDuration);
            telemetry.addData("Launcher Velocity", launcher.getVelocity());
            telemetry.update();
        }
    }
}
