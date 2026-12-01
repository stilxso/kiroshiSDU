package org.firstinspires.ftc.teamcode.dihbot.utils;

public class KalmanVelocity {
    private double vel = 0;
    private double accel = 0;

    private double pVV = 1e6, pVA = 0, pAA = 1e6;
    private boolean started = false;

    public void update(double measuredVel, double dt, double q, double r) {
        if (!started) {
            vel = measuredVel;
            accel = 0;
            started = true;
            return;
        }

        vel += accel * dt;

        double dt2 = dt * dt;
        double newVV = pVV + 2 * dt * pVA + dt2 * pAA + q * dt2 * dt / 3;
        double newVA = pVA + dt * pAA + q * dt2 / 2;
        double newAA = pAA + q * dt;
        pVV = newVV;
        pVA = newVA;
        pAA = newAA;

        double s = pVV + r;
        double kVel = pVV / s;
        double kAcc = pVA / s;
        double innovation = measuredVel - vel;

        vel += kVel * innovation;
        accel += kAcc * innovation;

        double oldVV = pVV, oldVA = pVA;
        pVV = (1 - kVel) * oldVV;
        pVA = (1 - kVel) * oldVA;
        pAA -= kAcc * oldVA;
    }

    public void reset() {
        started = false;
        pVV = 1e6;
        pVA = 0;
        pAA = 1e6;
    }

    public double getVel() {
        return vel;
    }

    public double getAccel() {
        return accel;
    }
}
