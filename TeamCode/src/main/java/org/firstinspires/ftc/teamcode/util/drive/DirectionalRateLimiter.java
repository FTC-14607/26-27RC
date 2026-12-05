package org.firstinspires.ftc.teamcode.util.drive;

import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * NEW FILE (Dec 5 2026, Claude). Like SlewRateLimiter, but the limit depends on which WAY the value
 * is changing, not on whether it's speeding up or slowing down.
 *
 * Why: the CAD mass model (auto/massmodel.py) says this robot is nose-heavy. Battery under the catapult
 * motors, center of gravity ~2.1 in behind the intake-side wheels, 5.5 in up, wheelbase 8.7 in. It starts
 * to tip toward the intake at ~0.38 g of acceleration toward the BACK of the robot, but takes ~1.2 g
 * the other way. So:
 *   value going DOWN (robot accelerating toward its back = braking while going intake-first, or
 *   speeding up rear-first)  -> limited to downRate (gentle, this is the jerk you saw)
 *   value going UP (accelerating toward the intake side) -> upRate (much faster is safe)
 * Rates are in units per second. For drive power, 1.0/s ~ 60 in/s^2 on this drivetrain.
 */
public class DirectionalRateLimiter {

    private final double upRate;
    private final double downRate;
    private final ElapsedTime timer = new ElapsedTime();
    private double value = 0;

    public DirectionalRateLimiter(double upRate, double downRate) {
        this.upRate = upRate;
        this.downRate = downRate;
    }

    public double calculate(double target) {
        double dt = timer.seconds();
        timer.reset();
        if (dt > 0.1) dt = 0.1;
        double change = target - value;
        if (change > upRate * dt) change = upRate * dt;
        if (change < -downRate * dt) change = -downRate * dt;
        value += change;
        return value;
    }

    public void reset(double newValue) {
        value = newValue;
        timer.reset();
    }
}
