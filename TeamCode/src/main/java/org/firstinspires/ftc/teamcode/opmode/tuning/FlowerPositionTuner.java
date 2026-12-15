package org.firstinspires.ftc.teamcode.opmode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.subsystems.FlowerSubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;

@TeleOp(name = "Flower Position Tuner", group = "Tuning")
public class FlowerPositionTuner extends ServoPositionTuner {

    @Override
    protected Setting[] settings() {
        return new Setting[]{
                new Setting("flowerUp", () -> Constants.flowerUp, v -> Constants.flowerUp = v,
                        () -> robot.flowerSubsystem.updateFlowerState(FlowerSubsystem.FlowerState.UP)),
                new Setting("flowerDown", () -> Constants.flowerDown, v -> Constants.flowerDown = v,
                        () -> robot.flowerSubsystem.updateFlowerState(FlowerSubsystem.FlowerState.DOWN))
        };
    }

}
