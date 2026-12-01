package org.firstinspires.ftc.teamcode.dihbot.robot;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.teamcode.dihbot.MasterController;
import org.firstinspires.ftc.teamcode.dihbot.consts.HoodConsts;
import org.firstinspires.ftc.teamcode.dihbot.consts.ShooterConsts;
import org.firstinspires.ftc.teamcode.dihbot.hardware.CachingEncoder;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.HoodSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.PushbackSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.StopperSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.dihbot.utils.ConfigLUT;
import org.firstinspires.ftc.teamcode.dihbot.utils.Field.Alliance;
import org.firstinspires.ftc.teamcode.dihbot.utils.RobotMotion;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class RobotContainer {
    private final MasterController masterController;
    private final ShooterSubsystem shooterSubsystem;
    private final TurretSubsystem turretSubsystem;
    private final HoodSubsystem hoodSubsystem;
    private final Follower follower;
    private final IntakeSubsystem intakeSubsystem;
    private final StopperSubsystem stopperSubsystem;
    private final PushbackSubsystem pushbackSubsystem;
    private final LimelightSubsystem limelightSubsystem;
    private final RobotMotion motion = new RobotMotion();

    private final Alliance alliance;
    private final ConfigLUT rpmLUT;
    private final ConfigLUT hoodLUT;

    public RobotContainer(HardwareMap hw, Alliance alliance){
        this.alliance = alliance;
        masterController = new MasterController(hw);

        follower = Constants.create(hw);

        MotorEx shooterL = new MotorEx(hw, "shooterL");
        MotorEx shooterR = new MotorEx(hw, "shooterR");
        shooterR.setCachingTolerance(0.001);
        shooterL.setCachingTolerance(0.001);
        CachingEncoder encoder = masterController.encoder(shooterL);
        shooterSubsystem = new ShooterSubsystem(shooterR, shooterL, encoder, masterController.getBattery());

        ServoEx turretL = new ServoEx(hw, "turretL");
        ServoEx turretR = new ServoEx(hw, "turretR");
        turretL.setCachingTolerance(0.001);
        turretR.setCachingTolerance(0.001);
        turretSubsystem = new TurretSubsystem(turretL, turretR);

        hoodSubsystem = new HoodSubsystem(new ServoEx(hw, "hood").setCachingTolerance(0.001));

        MotorEx intakeL = new MotorEx(hw, "intakeL");
        MotorEx intakeR = new MotorEx(hw, "intakeR");
        intakeR.setInverted(true);
        intakeL.setCachingTolerance(0.05);
        intakeR.setCachingTolerance(0.05);
        intakeSubsystem = new IntakeSubsystem(intakeL, intakeR);

        stopperSubsystem = new StopperSubsystem(new ServoEx(hw, "stopper"));
        pushbackSubsystem = new PushbackSubsystem(new ServoEx(hw, "pushback"));

        limelightSubsystem = new LimelightSubsystem(hw.tryGet(Limelight3A.class, "limelight"));

        rpmLUT = new ConfigLUT(() -> ShooterConsts.dx, () -> ShooterConsts.dy, () -> ShooterConsts.rpm);
        hoodLUT = new ConfigLUT(() -> ShooterConsts.dx, () -> ShooterConsts.dy, () -> HoodConsts.pos);
    }

    public void startLoop() {
        masterController.update();
    }

    public Alliance getAlliance() {
        return alliance;
    }

    public double[] shotOffset(Pose robot, Pose target) {
        return shotOffset(alliance, robot.x(), robot.y(), target.x(), target.y());
    }

    public static double[] shotOffset(Alliance alliance, double robotX, double robotY, double targetX, double targetY) {
        double dx = targetX - robotX;
        double dy = targetY - robotY;
        if (alliance == Alliance.BLUE) {
            dx = -dx;
            dy = -dy;
        }
        return new double[]{dx, dy};
    }

    public double shotRpm(Pose robot, Pose target) {
        double[] o = shotOffset(robot, target);
        return rpmLUT.get(o[0], o[1]);
    }

    public double shotHoodPos(Pose robot, Pose target) {
        double[] o = shotOffset(robot, target);
        return hoodLUT.get(o[0], o[1]);
    }

    public ConfigLUT getRpmLUT() {
        return rpmLUT;
    }

    public ConfigLUT getHoodLUT() {
        return hoodLUT;
    }

    public MasterController getMasterController() {
        return masterController;
    }

    public ShooterSubsystem getShooterSubsystem() {
        return shooterSubsystem;
    }

    public TurretSubsystem getTurretSubsystem() {
        return turretSubsystem;
    }

    public RobotMotion getMotion() {
        return motion;
    }

    public Follower getFollower() {
        return follower;
    }

    public HoodSubsystem getHoodSubsystem() {
        return hoodSubsystem;
    }

    public IntakeSubsystem getIntakeSubsystem() {
        return intakeSubsystem;
    }

    public StopperSubsystem getStopperSubsystem() {
        return stopperSubsystem;
    }

    public PushbackSubsystem getPushbackSubsystem() {
        return pushbackSubsystem;
    }

    public LimelightSubsystem getLimelightSubsystem() {
        return limelightSubsystem;
    }
}
