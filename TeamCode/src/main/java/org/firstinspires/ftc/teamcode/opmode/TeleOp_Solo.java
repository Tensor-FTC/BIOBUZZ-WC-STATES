package org.firstinspires.ftc.teamcode.opmode;

import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.hardware.RobotData;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.Globals;

@TeleOp(name = "TeleOp Solo")
public class TeleOp_Solo extends OpMode {

    private final Robot robot = Robot.getInstance();
    private final RobotData data = Robot.getInstance().data;

    private Command unjam = Command.NOOP;

    @Override
    public void init() {
        Globals.IS_AUTO = false;

        robot.initialize(hardwareMap, telemetry);
        robot.follower.setPose(data.currentPose);
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpadLeftWasPressed()) Globals.ALLIANCE = Globals.COLORS.RED;
        if (gamepad1.dpadRightWasPressed()) Globals.ALLIANCE = Globals.COLORS.BLUE;

        telemetry.addData("Alliance (dpad left = RED, right = BLUE)", Globals.ALLIANCE);
        telemetry.addData("Starting Pose", data.currentPose);
        telemetry.update();
    }

    @Override
    public void start() {
        robot.turretSubsystem.track().schedule();
    }

    @Override
    public void loop() {

        Scheduler.execute();

        robot.periodic();
        robot.updateData();
        robot.write();

        drive();

        if (gamepad1.rightBumperWasPressed()) robot.intakeBalls().schedule();
        if (gamepad1.leftBumperWasPressed()) robot.shoot().schedule();
        if (gamepad1.bWasPressed()) robot.intakeSubsystem.stow().schedule();
        if (gamepad1.aWasPressed()) robot.shooterSubsystem.toggle().schedule();
        if (gamepad1.yWasPressed()) robot.flowerSubsystem.toggle().schedule();

        if (gamepad1.dpadDownWasPressed()) {
            unjam = robot.unjam();
            unjam.schedule();
        }
        if (gamepad1.dpadDownWasReleased()) unjam.cancel();

        if (gamepad1.xWasPressed()) {
            Constants.robotCentric = !Constants.robotCentric;
            gamepad1.rumble(300);
        }

        // Face the robot away from your driver station wall, then press to reset field centric
        if (gamepad1.optionsWasPressed()) {
            robot.follower.setHeading(driverHeading());
            gamepad1.rumble(300);
        }

    }

    private void drive() {
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;

        if (Constants.robotCentric) {
            robot.follower.manual(forward, strafe, turn);
        } else {
            robot.follower.manual(ManualDrive.fieldCentric(forward, strafe, turn, data.currentPose.heading(), driverHeading()));
        }
    }

    private double driverHeading() {
        return Globals.ALLIANCE == Globals.COLORS.RED ? 0 : Math.PI;
    }

}
