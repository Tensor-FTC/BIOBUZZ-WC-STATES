package org.firstinspires.ftc.teamcode.opmode.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.firstinspires.ftc.teamcode.opmode.auto.AutonomousMethods.buildCurve;
import static org.firstinspires.ftc.teamcode.opmode.auto.AutonomousMethods.buildPath;
import static org.firstinspires.ftc.teamcode.opmode.auto.AutonomousMethods.pose;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.util.Globals;

@Config
@Autonomous(name = "Two Tip Red", preselectTeleOp = "TeleOp Solo")
public class Auto_TwoTip extends LinearOpMode {

    public static double startX = 53.88;
    public static double startY = 5.75;
    public static double startDegrees = 90;

    public static double shot1X = 53.88;
    public static double shot1Y = 18.75;
    public static double shot1Degrees = 90;

    public static double gardenAboveX = 6.85;
    public static double gardenAboveY = 16;
    public static double gardenAboveDegrees = 270;

    public static double gardenX = 6.85;
    public static double gardenY = 10.35;
    public static double gardenDegrees = 270;

    public static double shot2X = 49.75;
    public static double shot2Y = 118;
    public static double shot2Degrees = 350;

    public static double parkX = 15.25;
    public static double parkY = 114;
    public static double parkDegrees = 270;

    public static double gardenSpeed = 0.5;
    public static double gardenIntakeTime = 1500;

    public static Pose startPose;
    public static Path shot1Path, gardenAbovePath, gardenPath, shot2Path, parkPath;

    public void buildPaths() {
        startPose = pose(startX, startY, startDegrees);
        Pose shot1Pose = pose(shot1X, shot1Y, shot1Degrees);
        Pose gardenAbovePose = pose(gardenAboveX, gardenAboveY, gardenAboveDegrees);
        Pose gardenPose = pose(gardenX, gardenY, gardenDegrees);
        Pose shot2Pose = pose(shot2X, shot2Y, shot2Degrees);
        Pose parkPose = pose(parkX, parkY, parkDegrees);

        shot1Path = buildPath(startPose, shot1Pose);
        gardenAbovePath = buildCurve(shot1Pose, new Pose(30, 24), gardenAbovePose);
        gardenPath = buildPath(gardenAbovePose, gardenPose);
        shot2Path = buildCurve(gardenPose, new Pose(28, 30), new Pose(18, 90), shot2Pose);
        parkPath = buildPath(shot2Pose, parkPose);
    }

    @Override
    public void runOpMode() {
        Robot robot = Robot.getInstance();

        Globals.IS_AUTO = true;
        Globals.ALLIANCE = Globals.COLORS.RED;

        robot.initialize(hardwareMap, telemetry);

        buildPaths();
        robot.follower.setPose(startPose);

        while (opModeInInit()) {
            robot.periodic();
            robot.updateData();
            robot.write();
        }

        robot.follower.setPose(startPose);

        sequential(
                robot.shooterSubsystem.on(),
                robot.turretSubsystem.track(),

                // Tip 1: preloads into the audience side goal
                robot.follow(shot1Path),
                robot.shoot(),

                robot.follow(gardenAbovePath),
                robot.intakeBalls().raceWith(
                        robot.follow(gardenPath, gardenSpeed).then(waitMs(gardenIntakeTime))
                ),
                robot.intakeSubsystem.stow(),

                // Tip 2: garden balls into the rear side goal
                robot.follow(shot2Path),
                robot.shoot(),

                robot.shooterSubsystem.off(),
                robot.turretSubsystem.center(),
                robot.follow(parkPath)
        ).schedule();

        while (opModeIsActive()) {
            Scheduler.execute();

            robot.periodic();
            robot.updateData();
            robot.write();
        }
    }
}
