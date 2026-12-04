package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * A motor that backs itself out when it jams, so it doesn't burn out.
 *
 * Use it like a plain motor -- setPower() -- and call update() once every loop. update() reads
 * the motor's current. A stalled motor draws far more current than a running one, so if the
 * current stays above jamCurrent for confirmTime, it counts as a jam:
 *
 *   - Jammed while running forward: run in reverse at unjamPower for unjamTime, then go back
 *     to the power that was asked for.
 *   - Jammed while running in reverse: stop for unjamTime instead of driving into it.
 *   - maxJams jams in a row, each within jamWindow seconds of the one before: something is
 *     really stuck. Give up and leave the motor off. It tries again only when setPower() is
 *     called with a different power (e.g. a driver toggles it off and back on).
 *
 * The current has to STAY high for confirmTime because every motor draws a short surge of
 * current when it starts or changes direction; a single high reading isn't a jam.
 *
 * setPower() takes effect right away, so code that never calls update() still works -- it just
 * isn't protected. Every OpMode that should be protected must call update() every loop.
 *
 * The settings are per motor (the intake and feeder can need different ones), and public so a
 * test OpMode can change them while it runs.
 */
public class JamProtectedMotor {

    // ---------------- Settings (per motor) ----------------
    public double jamCurrent = 6000;    // mA. STARTING GUESS -- measure it (see GreenBotBaseOpMode)
    public double confirmTime = 0.15;   // s the current must stay above jamCurrent
    public double unjamPower = 0.5;     // power to back out at (used as a reverse power)
    public double unjamTime = 0.3;      // s to back out (or stop) for
    public int maxJams = 3;             // jams close together before giving up
    public double jamWindow = 5.0;      // s: jams further apart than this don't add up

    // ---------------- Hardware and state ----------------
    private final DcMotorEx motor;
    private final String name;          // for telemetry, e.g. "Intake"
    private final Telemetry telemetry;

    private enum State { RUNNING, UNJAMMING, JAMMED }
    private State state = State.RUNNING;

    private final ElapsedTime clock = new ElapsedTime();
    private double requestedPower = 0;  // what setPower() asked for
    private double appliedPower = 0;    // what the motor is actually getting
    private double current = 0;         // mA, last reading
    private double overSince = -1;      // when the current went over jamCurrent; -1 = it isn't
    private double unjamUntil = 0;      // when backing out ends
    private int jamsInARow = 0;         // jams within jamWindow of each other
    private double lastJamTime = -1;
    private int totalJams = 0;          // for telemetry

    public JamProtectedMotor(DcMotorEx motor, String name, Telemetry telemetry) {
        this.motor = motor;
        this.name = name;
        this.telemetry = telemetry;
    }

    // ---------------- Control ----------------

    /**
     * Run at this power (-1 to 1), like DcMotor.setPower(). Fine to call every loop with the same
     * power. A different power cancels backing out and, if it had given up, tries again.
     */
    public void setPower(double power) {
        if (power != requestedPower) {
            requestedPower = power;
            state = State.RUNNING;
            overSince = -1;
            if (power == 0) jamsInARow = 0;   // turned off: start counting jams over
        }
        if (state == State.RUNNING) apply(requestedPower);
    }

    /** Check for a jam and handle one. Call once every loop. */
    public void update() {
        double now = clock.seconds();

        if (state == State.UNJAMMING && now >= unjamUntil) {
            state = State.RUNNING;              // done backing out: back to what was asked for
            apply(requestedPower);
        }

        // Only watch for jams while running normally and turned on. (Backing out or given up:
        // nothing to watch. Off: nothing to protect, so skip the hub read.)
        boolean watching = state == State.RUNNING && requestedPower != 0;
        if (watching) {
            checkForJam(now);
        } else {
            overSince = -1;                     // start fresh when watching begins again
            if (requestedPower == 0) current = 0;
        }
    }

    /** Read the current; if it has stayed above jamCurrent for confirmTime, handle a jam. */
    private void checkForJam(double now) {
        current = motor.getCurrent(CurrentUnit.MILLIAMPS);  // a hub read: ~2 ms, once per loop

        if (current < jamCurrent) {
            overSince = -1;                     // normal
        } else if (overSince < 0) {
            overSince = now;                    // just went over: start the clock (could be a
                                                // start-up surge, so it's not a jam yet)
        }
        boolean stalled = overSince >= 0 && now - overSince >= confirmTime;

        if (stalled) {
            handleJam(now);
        }
    }

    /** Back out of a jam, or give up if it keeps jamming. */
    private void handleJam(double now) {
        overSince = -1;
        totalJams++;
        if (lastJamTime < 0 || now - lastJamTime > jamWindow) jamsInARow = 0;  // too long ago
        jamsInARow++;
        lastJamTime = now;

        if (jamsInARow >= maxJams) {
            state = State.JAMMED;               // give up: off until setPower() changes
            apply(0);
        } else {
            state = State.UNJAMMING;            // forward: back out; reverse: just stop
            unjamUntil = now + unjamTime;
            apply(requestedPower > 0 ? -unjamPower : 0);
        }
    }

    // ---------------- What it knows ----------------

    /** True while it's backing out of a jam. */
    public boolean isUnjamming() {
        return state == State.UNJAMMING;
    }

    /** True if it gave up after maxJams jams and is holding the motor off. */
    public boolean isJammed() {
        return state == State.JAMMED;
    }

    /** The current at the last update(), in mA (0 while the motor is off). */
    public double getCurrentMilliamps() {
        return current;
    }

    public double getRequestedPower() {
        return requestedPower;
    }

    /** Add a status line to telemetry. The caller still calls telemetry.update(). */
    public void showStatus() {
        String stateText;
        if (state == State.JAMMED) stateText = "JAMMED - gave up";
        else if (state == State.UNJAMMING) stateText = "UNJAMMING";
        else stateText = "ok";
        telemetry.addData(name, "%s   power %.2f   %.0f mA   jams %d",
                stateText, appliedPower, current, totalJams);
    }

    // ---------------- Helpers ----------------

    private void apply(double power) {
        appliedPower = power;
        motor.setPower(power);
    }
}
