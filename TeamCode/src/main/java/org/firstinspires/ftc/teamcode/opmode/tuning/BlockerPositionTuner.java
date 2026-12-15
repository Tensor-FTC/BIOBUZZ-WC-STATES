package org.firstinspires.ftc.teamcode.opmode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;

@TeleOp(name = "Blocker Position Tuner", group = "Tuning")
public class BlockerPositionTuner extends ServoPositionTuner {

    @Override
    protected Setting[] settings() {
        return new Setting[]{
                new Setting("blockerOpen", () -> Constants.blockerOpen, v -> Constants.blockerOpen = v,
                        () -> robot.transferSubsystem.updateBlockerState(TransferSubsystem.BlockerState.OPEN)),
                new Setting("blockerClosed", () -> Constants.blockerClosed, v -> Constants.blockerClosed = v,
                        () -> robot.transferSubsystem.updateBlockerState(TransferSubsystem.BlockerState.CLOSED))
        };
    }

}
