package org.firstinspires.ftc.teamcode.dihbot.utils;

import static org.firstinspires.ftc.teamcode.dihbot.consts.SwmConsts.*;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.dihbot.consts.TurretConsts;

public class RobotMotion {
    private final MedianFilter vxMedian = new MedianFilter();
    private final MedianFilter vyMedian = new MedianFilter();
    private final MedianFilter omegaMedian = new MedianFilter();
    private final ElapsedTime timer = new ElapsedTime();

    private Pose pose = new Pose(0, 0, 0);
    private double vx, vy, omega;
    private double ax, ay;
    private double jerk;
    private boolean started = false;

    public void update(Pose pose, Velocity measured) {
        double dt = Math.min(timer.seconds(), 0.1);
        timer.reset();
        this.pose = pose;

        double newVx = vxMedian.update(measured.vx, medianWindow);
        double newVy = vyMedian.update(measured.vy, medianWindow);
        omega = omegaMedian.update(measured.omega, medianWindow);

        if (!started || dt <= 0) {
            vx = newVx;
            vy = newVy;
            started = true;
            return;
        }

        double rawAx = (newVx - vx) / dt;
        double rawAy = (newVy - vy) / dt;
        vx = newVx;
        vy = newVy;

        double oldAx = ax, oldAy = ay;
        double accelBlend = blend(dt, accelTau);
        ax += accelBlend * (rawAx - ax);
        ay += accelBlend * (rawAy - ay);

        double rawJerk = Math.hypot(ax - oldAx, ay - oldAy) / dt;
        jerk += blend(dt, jerkTau) * (rawJerk - jerk);
    }

    public Pose releasePose() {
        double t = latencySec;
        double[] x = ahead(pose.x(), vx, ax, t);
        double[] y = ahead(pose.y(), vy, ay, t);
        return new Pose(x[0], y[0], pose.heading() + omega * t);
    }

    public Velocity releaseVelocity() {
        double t = latencySec;
        return new Velocity(ahead(0, vx, ax, t)[1], ahead(0, vy, ay, t)[1], omega);
    }

    public Pose virtualTarget(Pose target) {
        Pose release = releasePose();
        Velocity v = releaseVelocity();

        double h = release.heading();
        double rx = TurretConsts.offsetX * Math.cos(h) - TurretConsts.offsetY * Math.sin(h);
        double ry = TurretConsts.offsetX * Math.sin(h) + TurretConsts.offsetY * Math.cos(h);
        double shooterX = release.x() + rx;
        double shooterY = release.y() + ry;
        double shooterVx = v.vx - v.omega * ry;
        double shooterVy = v.vy + v.omega * rx;

        double aimX = target.x();
        double aimY = target.y();
        for (int i = 0; i < solverIterations; i++) {
            double flight = MathUtils.getFlightTime(Math.hypot(aimX - shooterX, aimY - shooterY));
            aimX = target.x() - shooterVx * flight;
            aimY = target.y() - shooterVy * flight;
        }
        return new Pose(aimX, aimY);
    }

    public boolean isSteady() {
        return jerk < maxFireJerk;
    }

    public double getAx() {
        return ax;
    }

    public double getAy() {
        return ay;
    }

    public double getJerk() {
        return jerk;
    }

    public void telemetry(DriverTelemetry tel) {
        tel.header("motion");
        tel.add("vx", vx);
        tel.add("vy", vy);
        tel.add("ax", ax);
        tel.add("ay", ay);
        tel.add("jerk", jerk);
        tel.status("steady", isSteady());
    }

    private static double[] ahead(double p, double v, double a, double t) {
        boolean stopsInTime = v * a < 0 && Math.abs(v) < Math.abs(a) * t;
        if (stopsInTime) {
            double stopTime = -v / a;
            return new double[]{p + 0.5 * v * stopTime, 0};
        }
        return new double[]{p + v * t + 0.5 * a * t * t, v + a * t};
    }

    private static double blend(double dt, double tau) {
        return tau > 0 ? 1 - Math.exp(-dt / tau) : 1;
    }
}
