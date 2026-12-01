package org.firstinspires.ftc.teamcode.dihbot.subsystems;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;
import com.seattlesolvers.solverslib.util.MathUtils;

import org.firstinspires.ftc.teamcode.dihbot.utils.DriverTelemetry;

import static org.firstinspires.ftc.teamcode.dihbot.consts.TurretConsts.*;

public class TurretSubsystem extends SubsystemBase {
    private ServoEx turretR;
    private ServoEx turretL;
    private double angle = 0;
    private double pos = 0;
    private double estAngle = 0;
    private double lastAngle = 0;
    private double dir = 0;
    private boolean reachable = true;
    private final ElapsedTime dtTimer = new ElapsedTime();

    public TurretSubsystem(ServoEx turretL, ServoEx turretR){
        this.turretL = turretL;
        this.turretR = turretR;
    }

    @Override
    public void periodic() {
        super.periodic();

        double dt = Math.min(dtTimer.seconds(), 0.1);
        dtTimer.reset();
        double step = turretDegPerSec * dt;
        estAngle += MathUtils.clamp(angle - estAngle, -step, step);

        turretL.set(pos);
        turretR.set(pos);
    }

    public void setPos(double pos) {
        this.pos = pos;
        this.angle = servoPrice != 0 ? (pos - centerPos) / servoPrice : 0;
    }

    public void setAngle(double angle) {
        double delta = angle - lastAngle;
        if (Math.abs(delta) > backlashHystDeg) {
            dir = Math.signum(delta);
            lastAngle = angle;
        }
        double raw = centerPos + (angle + dir * backlashDeg / 2) * servoPrice;
        reachable = raw >= minPos && raw <= maxPos;
        setPos(MathUtils.clamp(raw, minPos, maxPos));
    }

    public double getAngle() {
        return angle;
    }

    public double getEstimatedAngle() {
        return estAngle;
    }

    public boolean isAtTarget() {
        return Math.abs(angle - estAngle) < atTargetDeg;
    }

    public double getTrackingErrorDeg() {
        return angle - estAngle;
    }

    public boolean isReachable() {
        return reachable;
    }

    public void telemetry(DriverTelemetry tel) {
        tel.header("turret");
        tel.add("turret angle", angle);
        tel.add("turret est angle", estAngle);
        tel.add("turret pos", pos);
        tel.status("at target", isAtTarget());
        tel.status("reachable", reachable);
    }
}
