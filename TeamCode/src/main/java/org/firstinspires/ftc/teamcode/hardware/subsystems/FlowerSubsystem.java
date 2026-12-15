package org.firstinspires.ftc.teamcode.hardware.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.wrappers.BaseSubsystem;

public class FlowerSubsystem extends BaseSubsystem {

    private final Servo flower;

    private FlowerState flowerState;

    public enum FlowerState {
        UP,
        DOWN
    }

    public FlowerSubsystem(HardwareMap hardwareMap, String flower) {
        this.flower = hardwareMap.get(Servo.class, flower);

        this.flowerState = FlowerState.UP;

        Robot.getInstance().subsystems.add(this);
    }

    /* -------------------------------------------- COMMANDS -------------------------------------------- */

    public Command up() {
        return setFlowerState(FlowerState.UP);
    }

    public Command down() {
        return setFlowerState(FlowerState.DOWN);
    }

    public Command toggle() {
        return instant(() -> updateFlowerState(flowerState == FlowerState.UP ? FlowerState.DOWN : FlowerState.UP))
                .requiring(this);
    }

    private Command setFlowerState(FlowerState state) {
        return instant(() -> updateFlowerState(state)).requiring(this);
    }

    /* -------------------------------------------- STATE -------------------------------------------- */

    public void updateFlowerState(FlowerState state) {
        this.flowerState = state;
    }

    private double getFlowerStatePosition(FlowerState state) {
        switch (state) {
            case DOWN:
                return Constants.flowerDown;
            default:
                return Constants.flowerUp;
        }
    }

    public FlowerState getFlowerState() {
        return flowerState;
    }

    @Override
    public void updateData() {
        Robot.getInstance().data.flowerState = flowerState;
    }

    @Override
    public void periodic() {
        flower.setPosition(getFlowerStatePosition(flowerState));
    }

}
