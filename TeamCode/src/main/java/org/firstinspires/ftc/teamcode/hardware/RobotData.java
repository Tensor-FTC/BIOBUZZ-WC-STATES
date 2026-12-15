package org.firstinspires.ftc.teamcode.hardware;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.subsystems.FlowerSubsystem;
import org.firstinspires.ftc.teamcode.hardware.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.hardware.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.hardware.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.hardware.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.Globals;

import java.util.Arrays;

import gay.zharel.fateweaver.schemas.CustomStructSchema;
import gay.zharel.fateweaver.schemas.DoubleSchema;
import gay.zharel.fateweaver.schemas.FateSchema;
import gay.zharel.fateweaver.telemetry.Fate;
import gay.zharel.fateweaver.telemetry.FateTable;

public class RobotData {

    public long loopTime = System.currentTimeMillis();
    public long loopTimeMs = 0;

    public Pose currentPose = new Pose(0, 0, 0);
    public Pose goalPose = new Pose(0, 0, 0);
    public Pose aimPoint = new Pose(0, 0, 0);
    public double goalDistance = 0;

    public IntakeSubsystem.IntakeState intakeState = IntakeSubsystem.IntakeState.STOP;
    public IntakeSubsystem.PivotState intakePivotState = IntakeSubsystem.PivotState.UP;
    public boolean intakeFull = false;

    public ShooterSubsystem.ShooterState shooterState = ShooterSubsystem.ShooterState.OFF;
    public double shooterVelocity = 0;
    public double shooterTargetVelocity = 0;
    public double shooterPower = 0;
    public double hoodPosition = 0;

    public TransferSubsystem.TransferState transferState = TransferSubsystem.TransferState.STOP;
    public TransferSubsystem.BlockerState blockerState = TransferSubsystem.BlockerState.CLOSED;

    public TurretSubsystem.TurretState turretState = TurretSubsystem.TurretState.CENTER;
    public double turretAngle = 0;

    public FlowerSubsystem.FlowerState flowerState = FlowerSubsystem.FlowerState.UP;

    // Pedro's Pose has no public fields, so tell FateWeaver how to write it (AdvantageScope reads it as a Pose2d)
    private static final CustomStructSchema<Pose> POSE_SCHEMA = new CustomStructSchema<>(
            "Pose2d",
            Arrays.asList("x", "y", "heading"),
            Arrays.<FateSchema<?>>asList(DoubleSchema.INSTANCE, DoubleSchema.INSTANCE, DoubleSchema.INSTANCE),
            pose -> Arrays.<Object>asList(pose.x(), pose.y(), pose.heading())
    );

    private final FateTable robotLog = Fate.table("Robot");
    private final FateTable intakeLog = Fate.table("Intake");
    private final FateTable shooterLog = Fate.table("Shooter");
    private final FateTable transferLog = Fate.table("Transfer");
    private final FateTable turretLog = Fate.table("Turret");
    private final FateTable flowerLog = Fate.table("Flower");

    public void write(Telemetry telemetry) {

        loopTimeMs = System.currentTimeMillis() - loopTime;
        loopTime = System.currentTimeMillis();
        telemetry.addData("LOOP TIME", loopTimeMs);

        telemetry.addLine();

        telemetry.addData("ALLIANCE", Globals.ALLIANCE);
        telemetry.addData("POSE", "x %.1f  y %.1f  h %.0f", currentPose.x(), currentPose.y(), Math.toDegrees(currentPose.heading()));
        telemetry.addData("GOAL DISTANCE", "%.1f", goalDistance);
        telemetry.addLine(Constants.robotCentric ? "ROBOT CENTRIC" : "FIELD CENTRIC");

        telemetry.addLine();

        telemetry.addData("Intake State", intakeState);
        telemetry.addData("Intake Pivot State", intakePivotState);
        telemetry.addData("Intake Full", intakeFull);

        telemetry.addLine();

        telemetry.addData("Shooter State", shooterState);
        telemetry.addData("Shooter Velocity", "%.0f / %.0f", shooterVelocity, shooterTargetVelocity);
        telemetry.addData("Shooter Power", "%.2f", shooterPower);
        telemetry.addData("Hood Position", "%.3f", hoodPosition);

        telemetry.addLine();

        telemetry.addData("Transfer State", transferState);
        telemetry.addData("Blocker State", blockerState);

        telemetry.addLine();

        telemetry.addData("Turret State", turretState);
        telemetry.addData("Turret Angle", "%.1f", turretAngle);

        telemetry.addLine();

        telemetry.addData("Flower State", flowerState);

        telemetry.update();
    }

    public void log() {

        robotLog.log("LoopTime", loopTimeMs);
        robotLog.log("Alliance", Globals.ALLIANCE);
        robotLog.log("Pose", currentPose, POSE_SCHEMA);
        robotLog.log("Goal", goalPose, POSE_SCHEMA);
        robotLog.log("AimPoint", aimPoint, POSE_SCHEMA);
        robotLog.log("GoalDistance", goalDistance);

        intakeLog.log("State", intakeState);
        intakeLog.log("PivotState", intakePivotState);
        intakeLog.log("Full", intakeFull);

        shooterLog.log("State", shooterState);
        shooterLog.log("Velocity", shooterVelocity);
        shooterLog.log("TargetVelocity", shooterTargetVelocity);
        shooterLog.log("Power", shooterPower);
        shooterLog.log("HoodPosition", hoodPosition);

        transferLog.log("State", transferState);
        transferLog.log("BlockerState", blockerState);

        turretLog.log("State", turretState);
        turretLog.log("Angle", turretAngle);

        flowerLog.log("State", flowerState);
    }

}
