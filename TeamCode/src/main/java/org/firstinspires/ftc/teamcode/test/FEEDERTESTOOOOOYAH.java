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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.base.GreenBotBaseOpMode;

@TeleOp(name = "FEEDERTEST", group = "Test")
public class FEEDERTESTOOOOOYAH extends GreenBotBaseOpMode {

    private static final double FEEDER_POWER_MIN = 0.3;
    private static final double SPEED_INCREMENT = 0.1;
    private static final double FEEDER_POWER_MAX = ;
    private static double feederpowermin = FEEDER_POWER_MIN;

    private boolean intakeOn = true;
    private boolean intakeReversed = false;

    // Launcher top-speed test (hold right trigger): full power with no velocity control, to
    // measure the flywheel's real top speed and from it the launcher's KF.

    @Override
    public void runOpMode() {

        config();
        // Raw power instead of the hub's velocity control, so full power really is full power.

        waitForStart();

        while (opModeIsActive()) {
            feeder.setPower(gamepad1.x ? feederpowermin : FEEDER_POWER_MIN);

            if (gamepad1.dpadRightWasPressed()) {
                feederpowermin += SPEED_INCREMENT;
            }
            if (gamepad1.dpadLeftWasPressed()) {
                feederpowermin -= SPEED_INCREMENT;
            }

            if (gamepad1.leftBumperWasPressed()) {
                intakeOn = !intakeOn;
            }
            if (gamepad1.rightBumperWasPressed()) {
                intakeReversed = !intakeReversed;
            }
            if (intakeOn) {
                intake.setPower(0.8);
            }
            if (!intakeOn) {
                intake.setPower(0);
            }

        }
    }
}
