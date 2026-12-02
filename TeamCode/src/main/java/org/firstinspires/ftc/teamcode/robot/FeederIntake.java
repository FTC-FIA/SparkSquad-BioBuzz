package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Runs the intake and the feeder (transfer) together, pulsing both so pollen doesn't jam.
 *
 * Why pulse? Run steadily, the feeder seizes up if it's slow, and delivers pollen to the launcher
 * too early if it's fast. Rocking it forward and back keeps the pollen moving without pushing it
 * through. The intake can seize up too, so it pulses between on and off -- never reverse, so it
 * doesn't spit out pollen it has already brought in.
 *
 * Modes:
 *   OFF   - both motors stopped. update() leaves the motors alone, so other code can still set
 *           them directly.
 *   HOLD  - intake and hold: the intake pulses on/off and the feeder rocks forward/back at
 *           HOLD_FEEDER_POWER -- enough to keep pollen from jamming, not enough to launch it.
 *   SHOOT - the feeder rocks at SHOOT_FEEDER_POWER, longer forward than back, to push pollen into
 *           the launcher; the intake keeps pulsing to bring more in. While the launcher isn't at
 *           speed (spinning up, or recovering after a shot) the feeder holds instead, so pollen
 *           isn't fed into a slow flywheel.
 *   EJECT - both run in reverse, steadily, to clear a jam or spit pollen out.
 *
 * Typical use:
 * <pre>
 *     feederIntake.hold();         // or setMode(FeederIntake.Mode.HOLD)
 *     while (...) {
 *         ...
 *         feederIntake.update();   // once every loop -- the pulsing only happens in update()
 *     }
 * </pre>
 * It's fine to call hold()/shoot()/etc. every loop: the pulse pattern only restarts when the mode
 * actually changes.
 */
public class FeederIntake {

    public enum Mode { OFF, HOLD, SHOOT, EJECT }

    // ---------------- Tuning ----------------
    // Public static so a test OpMode can change them live (see FeederIntakeTest). Times in seconds.

    // HOLD: the feeder rocks forward and back gently.
    public static double HOLD_FEEDER_FWD_PULSE = 0.25;
    public static double HOLD_FEEDER_REV_PULSE = 0.25;
    public static double HOLD_FEEDER_POWER = 0.3;

    // SHOOT: the feeder rocks harder, and longer forward than back, so pollen moves up.
    public static double SHOOT_FEEDER_FWD_PULSE = 0.5;
    public static double SHOOT_FEEDER_REV_PULSE = 0.25;
    public static double SHOOT_FEEDER_POWER = 1.0;

    // Intake, in HOLD and SHOOT: on, then briefly off. It never reverses.
    public static double INTAKE_ON_PULSE = 0.7;
    public static double INTAKE_OFF_PULSE = 0.1;
    public static double INTAKE_POWER = 1.0;

    // How far into its on/off cycle the intake starts when a mode begins, in seconds. Use it to
    // keep the intake's off moment from lining up with the feeder changing direction. It matters
    // most in SHOOT, where the two cycles (0.75 s and 0.8 s by default) are so close in length
    // that they barely drift apart over a whole volley; in HOLD (0.5 s and 0.8 s) they drift
    // through every combination every 4 seconds anyway.
    public static double INTAKE_PHASE_OFFSET = 0.0;

    // EJECT: both motors in reverse at this power.
    public static double EJECT_POWER = 1.0;

    // ---------------- Hardware and state ----------------
    private final DcMotorEx intake;
    private final DcMotorEx feeder;
    private final Launcher launcher;    // may be null: then SHOOT always feeds
    private final Telemetry telemetry;

    private Mode mode = Mode.OFF;
    private final ElapsedTime clock = new ElapsedTime();  // restarts whenever the mode changes
    private double intakePower = 0;     // last powers sent, for telemetry
    private double feederPower = 0;
    private boolean waitingForLauncher = false;

    public FeederIntake(DcMotorEx intake, DcMotorEx feeder, Launcher launcher, Telemetry telemetry) {
        this.intake = intake;
        this.feeder = feeder;
        this.launcher = launcher;
        this.telemetry = telemetry;
    }

    // ---------------- Control ----------------

    /**
     * Switch modes. Calling it again with the mode it's already in does nothing, so it's safe to
     * call every loop. A new mode starts at the beginning of its pulse pattern (feeder forward,
     * intake on) and takes effect right away.
     */
    public void setMode(Mode newMode) {
        if (newMode == mode) return;
        mode = newMode;
        clock.reset();
        if (mode == Mode.OFF) {
            setPowers(0, 0);
        } else {
            update();
        }
    }

    public void hold()  { setMode(Mode.HOLD); }
    public void shoot() { setMode(Mode.SHOOT); }
    public void eject() { setMode(Mode.EJECT); }
    public void stop()  { setMode(Mode.OFF); }

    public Mode getMode() {
        return mode;
    }

    /** Set the motor powers for this moment of the pulse pattern. Call once every loop. */
    public void update() {
        double t = clock.seconds();
        waitingForLauncher = false;

        switch (mode) {
            case OFF:
                return;     // leave the motors alone

            case EJECT:
                setPowers(-EJECT_POWER, -EJECT_POWER);
                return;

            case HOLD:
                setPowers(intakePulse(t), holdFeederPulse(t));
                return;

            case SHOOT:
                waitingForLauncher = launcher != null && !launcher.isAtSpeed();
                double feed = waitingForLauncher
                        ? holdFeederPulse(t)
                        : pulse(t, SHOOT_FEEDER_FWD_PULSE, SHOOT_FEEDER_REV_PULSE,
                                SHOOT_FEEDER_POWER, -SHOOT_FEEDER_POWER);
                setPowers(intakePulse(t), feed);
                return;
        }
    }

    // ---------------- Telemetry ----------------

    /** Add the mode and motor powers to telemetry. The caller still calls telemetry.update(). */
    public void showStatus() {
        String state = mode.toString();
        if (waitingForLauncher) state += " (waiting for launcher)";
        telemetry.addData("Feeder/Intake", "%s   feeder %.2f   intake %.2f",
                state, feederPower, intakePower);
    }

    // ---------------- Helpers ----------------

    private double holdFeederPulse(double t) {
        return pulse(t, HOLD_FEEDER_FWD_PULSE, HOLD_FEEDER_REV_PULSE,
                HOLD_FEEDER_POWER, -HOLD_FEEDER_POWER);
    }

    private double intakePulse(double t) {
        return pulse(t + INTAKE_PHASE_OFFSET, INTAKE_ON_PULSE, INTAKE_OFF_PULSE, INTAKE_POWER, 0);
    }

    /**
     * A repeating two-part pattern: firstPower for firstTime seconds, then secondPower for
     * secondTime seconds, then again. Returns the power for time t into the pattern.
     */
    private static double pulse(double t, double firstTime, double secondTime,
                                double firstPower, double secondPower) {
        double period = firstTime + secondTime;
        if (period <= 0) return firstPower;
        return (t % period) < firstTime ? firstPower : secondPower;
    }

    private void setPowers(double newIntakePower, double newFeederPower) {
        intakePower = newIntakePower;
        feederPower = newFeederPower;
        intake.setPower(intakePower);
        feeder.setPower(feederPower);
    }
}
