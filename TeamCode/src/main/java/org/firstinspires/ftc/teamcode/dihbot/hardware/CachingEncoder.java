package org.firstinspires.ftc.teamcode.dihbot.hardware;

import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

public class CachingEncoder {
    private final MotorEx motor;

    private boolean freshPosition, freshVelocity;
    private int position, offset;
    private double velocity;
    private int sign = 1;

    public CachingEncoder(MotorEx motor) {
        this.motor = motor;
    }

    public void update() {
        freshPosition = false;
        freshVelocity = false;
    }

    public int getPosition() {
        if (!freshPosition) {
            position = motor.getCurrentPosition();
            freshPosition = true;
        }
        return sign * (position - offset);
    }

    public double getVelocity() {
        if (!freshVelocity) {
            velocity = motor.getVelocity();
            freshVelocity = true;
        }
        return sign * velocity;
    }

    public void reset() {
        offset = motor.getCurrentPosition();
        position = offset;
        freshPosition = true;
    }

    public void setReversed(boolean reversed) {
        sign = reversed ? -1 : 1;
    }

    public MotorEx getMotor() {
        return motor;
    }
}
