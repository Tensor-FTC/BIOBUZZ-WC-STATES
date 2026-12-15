package org.firstinspires.ftc.teamcode.hardware;

import static com.pedropathing.ivy.commands.Commands.onInterrupt;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.subsystems.FlowerSubsystem;
import org.firstinspires.ftc.teamcode.hardware.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.hardware.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.hardware.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.hardware.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.util.Configuration;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.Globals;
import org.firstinspires.ftc.teamcode.util.PoseConstants;
import org.firstinspires.ftc.teamcode.util.wrappers.BaseSubsystem;

import java.util.ArrayList;

public class Robot {

    public Telemetry telemetry;

    public RobotData data = new RobotData();

    public Follower follower;

    public IntakeSubsystem intakeSubsystem;
    public ShooterSubsystem shooterSubsystem;
    public TransferSubsystem transferSubsystem;
    public TurretSubsystem turretSubsystem;
    public FlowerSubsystem flowerSubsystem;

    public ArrayList<BaseSubsystem> subsystems;

    public Configuration names = new Configuration();

    private static Robot instance = null;

    public void initialize(HardwareMap hardwareMap, Telemetry telemetry_) {

        Scheduler.reset();

        telemetry = new MultipleTelemetry(telemetry_, FtcDashboard.getInstance().getTelemetry());

        subsystems = new ArrayList<>();

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        this.follower = PedroConstants.create(hardwareMap);

        this.intakeSubsystem = new IntakeSubsystem(hardwareMap, names.intake, names.ballSensor, names.intakePivot);
        this.shooterSubsystem = new ShooterSubsystem(hardwareMap, names.shooter1, names.shooter2, names.hood);
        this.transferSubsystem = new TransferSubsystem(hardwareMap, names.transfer, names.blocker);
        this.turretSubsystem = new TurretSubsystem(hardwareMap, names.turretLeft, names.turretRight);
        this.flowerSubsystem = new FlowerSubsystem(hardwareMap, names.flower);

    }

    /* -------------------------------------------- COMMANDS -------------------------------------------- */

    public Command intakeBalls() {
        return sequential(
                transferSubsystem.closeBlocker(),
                transferSubsystem.stop(),
                intakeSubsystem.intakeUntilFull()
        );
    }

    // stopFeeding runs whenever the shot ends, whether it finished or was interrupted
    public Command shoot() {
        return sequential(
                turretSubsystem.track(),
                shooterSubsystem.on(),
                waitMs(Constants.shotReadyTimeout).until(shooterSubsystem::isReady),
                transferSubsystem.openBlocker(),
                waitMs(Constants.blockerOpenTime),
                transferSubsystem.feed(),
                intakeSubsystem.run(),
                waitMs(Constants.shootTime)
        ).raceWith(onInterrupt(this::stopFeeding));
    }

    // Runs until cancelled, then stops feeding
    public Command unjam() {
        return parallel(
                intakeSubsystem.reverse(),
                transferSubsystem.reverse(),
                onInterrupt(this::stopFeeding)
        );
    }

    private void stopFeeding() {
        intakeSubsystem.updateIntakeState(IntakeSubsystem.IntakeState.STOP);
        transferSubsystem.updateTransferState(TransferSubsystem.TransferState.STOP);
        transferSubsystem.updateBlockerState(TransferSubsystem.BlockerState.CLOSED);
    }

    public Command follow(Path path) {
        return PedroCommands.follow(follower, path);
    }

    public Command follow(Path path, double speed) {
        return follow(path.with(PedroConstants.foresightConfig.maxPathSpeed.at(speed)));
    }

    /* -------------------------------------------- LOOP -------------------------------------------- */

    public void write() {
        this.data.write(telemetry);
        this.data.log();
    }

    public void periodic() {
        for (BaseSubsystem subsystem : subsystems) {
            subsystem.periodic();
        }

        this.follower.update();
    }

    public void updateData() {
        for (BaseSubsystem subsystem : subsystems) {
            subsystem.updateData();
        }
        this.data.currentPose = this.follower.pose();
        this.data.goalPose = getGoal();
        this.data.aimPoint = getAimPoint();
        this.data.goalDistance = getGoalDistance();
    }

    public Pose getTurretPose() {
        Pose pose = follower.pose();
        return new Pose(
                pose.x() + Constants.turretOffsetX * Math.cos(pose.heading()),
                pose.y() + Constants.turretOffsetX * Math.sin(pose.heading()),
                pose.heading()
        );
    }

    public Pose getGoal() {
        boolean onRearSide = follower.pose().y() > PoseConstants.FIELD_CENTER;

        if (Globals.ALLIANCE == Globals.COLORS.RED) {
            return onRearSide ? PoseConstants.Goal.redRear : PoseConstants.Goal.redAudience;
        }
        return onRearSide ? PoseConstants.Goal.blueRear : PoseConstants.Goal.blueAudience;
    }

    // Where to aim so the ball lands in the goal while the robot is moving: the goal shifted back by how far
    // the robot carries the ball during its flight. Flight time depends on distance, so this settles in a few passes.
    public Pose getAimPoint() {
        Pose turret = getTurretPose();
        Pose goal = getGoal();
        Velocity velocity = follower.velocity();
        if (Constants.ballSpeed <= 0) return goal;

        Pose aim = goal;
        for (int i = 0; i < 3; i++) {
            double flightTime = turret.distance(aim) / Constants.ballSpeed;
            aim = new Pose(goal.x() - velocity.vx * flightTime, goal.y() - velocity.vy * flightTime, 0);
        }
        return aim;
    }

    public double getGoalDistance() {
        return getTurretPose().distance(getAimPoint());
    }

    public static Robot getInstance() {
        if (instance == null) {
            instance = new Robot();
        }
        return instance;
    }

}
