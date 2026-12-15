package org.firstinspires.ftc.teamcode.opmode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.util.Globals;

import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

/*
 * Moves a servo through its real subsystem (same direction, PWM range and offsets as a match) while you
 * change the Constants value behind it. Changes are live until the robot restarts: copy them into Constants.java.
 *
 * Gamepad 1: A next setting   dpad up/down +/- 0.01   dpad right/left +/- 0.001
 */
public abstract class ServoPositionTuner extends OpMode {

    protected static class Setting {
        final String name;
        final DoubleSupplier get;
        final DoubleConsumer set;
        final Runnable select;

        Setting(String name, DoubleSupplier get, DoubleConsumer set, Runnable select) {
            this.name = name;
            this.get = get;
            this.set = set;
            this.select = select;
        }
    }

    protected Robot robot;
    private Setting[] settings;
    private int selected = 0;

    // Each setting names its Constants field and puts the subsystem in the state that uses it
    protected abstract Setting[] settings();

    @Override
    public void init() {
        Globals.IS_AUTO = false;
        robot = Robot.getInstance();
        robot.initialize(hardwareMap, telemetry);
        settings = settings();
    }

    @Override
    public void start() {
        settings[selected].select.run();
    }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed()) {
            selected = (selected + 1) % settings.length;
            settings[selected].select.run();
        }

        double change = 0;
        if (gamepad1.dpadUpWasPressed()) change += 0.01;
        if (gamepad1.dpadDownWasPressed()) change -= 0.01;
        if (gamepad1.dpadRightWasPressed()) change += 0.001;
        if (gamepad1.dpadLeftWasPressed()) change -= 0.001;

        Setting setting = settings[selected];
        setting.set.accept(Range.clip(setting.get.getAsDouble() + change, 0, 1));

        robot.periodic();
        robot.updateData();

        robot.telemetry.addData("Setting", "%s (%d of %d)", setting.name, selected + 1, settings.length);
        robot.telemetry.addData("Copy into Constants.java", "public static double %s = %.3f;", setting.name, setting.get.getAsDouble());
        robot.telemetry.addLine();
        robot.telemetry.addLine("A: next setting   Dpad up/down: +/- 0.01   Dpad right/left: +/- 0.001");
        robot.telemetry.update();
    }

}
