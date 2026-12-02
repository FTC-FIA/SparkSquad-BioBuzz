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

import org.firstinspires.ftc.teamcode.base.GreenBotBaseOpMode;
import org.firstinspires.ftc.teamcode.robot.FeederIntake;
import org.firstinspires.ftc.teamcode.robot.Launcher;

/**
 * Tries out FeederIntake and tunes its pulsing live.
 *
 *   (nothing held)  HOLD, launcher off
 *   Right bumper    SHOOT (hold): launcher spins up; the feeder holds until it's at speed
 *   B               EJECT (hold)
 *   X               pause / resume (OFF)
 *   D-pad up/down   pick a setting
 *   D-pad L/R       change it
 *
 * Changes are made to FeederIntake's settings themselves, so TeleOp and the autons use them too
 * -- but only until the Robot Controller app restarts. Copy values that work into
 * FeederIntake.java.
 */
@TeleOp(name = "Feeder + Intake Test", group = "Test")
public class FeederIntakeTest extends GreenBotBaseOpMode {

    private static final String[] NAMES = {
            "HOLD_FEEDER_FWD_PULSE",
            "HOLD_FEEDER_REV_PULSE",
            "HOLD_FEEDER_POWER",
            "SHOOT_FEEDER_FWD_PULSE",
            "SHOOT_FEEDER_REV_PULSE",
            "SHOOT_FEEDER_POWER",
            "INTAKE_ON_PULSE",
            "INTAKE_OFF_PULSE",
            "INTAKE_PHASE_OFFSET",
    };
    private static final double STEP = 0.05;   // seconds for times, power for powers

    private int selected = 0;
    private boolean paused = false;

    @Override
    public void runOpMode() {
        config();

        while (opModeInInit()) {
            showSettings();
            telemetry.update();
        }

        waitForStart();

        while (opModeIsActive()) {

            // pick and change a setting
            if (gamepad1.dpadUpWasPressed()) {
                selected = (selected + NAMES.length - 1) % NAMES.length;
            }
            if (gamepad1.dpadDownWasPressed()) {
                selected = (selected + 1) % NAMES.length;
            }
            if (gamepad1.dpadRightWasPressed()) {
                set(selected, get(selected) + STEP);
            }
            if (gamepad1.dpadLeftWasPressed()) {
                set(selected, get(selected) - STEP);
            }

            // pick the mode
            if (gamepad1.xWasPressed()) {
                paused = !paused;
            }
            if (paused) {
                launcher.stop();
                feederIntake.stop();
            } else if (gamepad1.b) {
                launcher.stop();
                feederIntake.eject();
            } else if (gamepad1.right_bumper) {
                launcher.setTargetVelocity(Launcher.SHOOT_VELOCITY);
                feederIntake.shoot();
            } else {
                launcher.stop();
                feederIntake.hold();
            }
            feederIntake.update();
            updateLights();

            feederIntake.showStatus();
            launcher.showStatus();
            showSettings();
            telemetry.update();
        }

        feederIntake.stop();
        launcher.stop();
    }

    private void showSettings() {
        telemetry.addLine("RB = SHOOT (hold)   B = EJECT (hold)   X = pause");
        telemetry.addLine("D-pad up/down = pick, L/R = change");
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addData((i == selected ? "> " : "   ") + NAMES[i], "%.2f", get(i));
        }
        telemetry.addLine("INTAKE_PHASE_OFFSET takes effect when the mode changes.");
        telemetry.addLine("Copy good values into FeederIntake.java -- they reset on app restart.");
    }

    private double get(int i) {
        switch (i) {
            case 0: return FeederIntake.HOLD_FEEDER_FWD_PULSE;
            case 1: return FeederIntake.HOLD_FEEDER_REV_PULSE;
            case 2: return FeederIntake.HOLD_FEEDER_POWER;
            case 3: return FeederIntake.SHOOT_FEEDER_FWD_PULSE;
            case 4: return FeederIntake.SHOOT_FEEDER_REV_PULSE;
            case 5: return FeederIntake.SHOOT_FEEDER_POWER;
            case 6: return FeederIntake.INTAKE_ON_PULSE;
            case 7: return FeederIntake.INTAKE_OFF_PULSE;
            default: return FeederIntake.INTAKE_PHASE_OFFSET;
        }
    }

    /** Times can't go below 0; powers stay between 0 and 1. Rounded so 0.05 steps stay clean. */
    private void set(int i, double value) {
        value = Math.round(value * 100) / 100.0;
        value = Math.max(0.0, value);
        switch (i) {
            case 0: FeederIntake.HOLD_FEEDER_FWD_PULSE = value; break;
            case 1: FeederIntake.HOLD_FEEDER_REV_PULSE = value; break;
            case 2: FeederIntake.HOLD_FEEDER_POWER = Math.min(1.0, value); break;
            case 3: FeederIntake.SHOOT_FEEDER_FWD_PULSE = value; break;
            case 4: FeederIntake.SHOOT_FEEDER_REV_PULSE = value; break;
            case 5: FeederIntake.SHOOT_FEEDER_POWER = Math.min(1.0, value); break;
            case 6: FeederIntake.INTAKE_ON_PULSE = value; break;
            case 7: FeederIntake.INTAKE_OFF_PULSE = value; break;
            default: FeederIntake.INTAKE_PHASE_OFFSET = value; break;
        }
    }
}
