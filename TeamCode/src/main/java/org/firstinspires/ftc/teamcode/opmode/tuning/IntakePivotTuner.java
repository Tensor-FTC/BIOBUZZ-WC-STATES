package org.firstinspires.ftc.teamcode.opmode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;

@TeleOp(name = "Intake Pivot Tuner", group = "Tuning")
public class IntakePivotTuner extends ServoPositionTuner {

    @Override
    protected Setting[] settings() {
        return new Setting[]{
                new Setting("intakePivotUp", () -> Constants.intakePivotUp, v -> Constants.intakePivotUp = v,
                        () -> robot.intakeSubsystem.updatePivotState(IntakeSubsystem.PivotState.UP)),
                new Setting("intakePivotDown", () -> Constants.intakePivotDown, v -> Constants.intakePivotDown = v,
                        () -> robot.intakeSubsystem.updatePivotState(IntakeSubsystem.PivotState.DOWN))
        };
    }

}
