package org.firstinspires.ftc.teamcode.util.drive;

import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * NEW FILE (Dec 4 2026, Claude). Limits how fast a value (a stick input or a motor power) is allowed
 * to change, with a separate, gentler limit for slowing down than for speeding up.
 *
 * Why it exists: in the Dec 4 video the robot jerks forward when it stops. Letting go of the stick
 * sent the drive power from 1 to 0 in a single loop, and with the motors in BRAKE mode the wheels
 * stop almost instantly while the tall robot keeps going, so it pitches forward. Ramping the power
 * down over a fraction of a second stops it smoothly instead.
 *
 * Rates are in "units per second": with an input from -1 to 1, a decel rate of 3.0 means
 * full speed to stopped takes about 1/3 s.
 */
public class SlewRateLimiter {

    private final double accelRate;   // max change per second while |value| is growing
    private final double decelRate;   // max change per second while |value| is shrinking or flipping sign
    private final ElapsedTime timer = new ElapsedTime();
    private double value = 0;

    public SlewRateLimiter(double accelRate, double decelRate) {
        this.accelRate = accelRate;
        this.decelRate = decelRate;
    }

    /** Call once per loop with the requested value; returns the ramped value to actually use. */
    public double calculate(double target) {
        double dt = timer.seconds();
        timer.reset();
        if (dt > 0.1) dt = 0.1;   // after a pause (first loop, a long telemetry update) don't jump all at once

        // slowing down = getting closer to 0, or crossing to the other direction
        boolean slowingDown = Math.abs(target) < Math.abs(value) || Math.signum(target) != Math.signum(value);
        double maxStep = (slowingDown ? decelRate : accelRate) * dt;

        double change = target - value;
        if (change > maxStep) change = maxStep;
        if (change < -maxStep) change = -maxStep;
        value += change;
        return value;
    }

    /** Jump straight to a value (e.g. 0 when an auto-drive macro takes over). */
    public void reset(double newValue) {
        value = newValue;
        timer.reset();
    }
}
