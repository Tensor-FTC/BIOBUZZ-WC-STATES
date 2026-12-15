package org.firstinspires.ftc.teamcode.opmode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.util.Constants;

// Line the shooter up with the robot's front (a tile seam under the robot helps)
@TeleOp(name = "Turret Center Tuner", group = "Tuning")
public class TurretCenterTuner extends ServoPositionTuner {

    @Override
    protected Setting[] settings() {
        return new Setting[]{
                new Setting("turretCenter", () -> Constants.turretCenter, v -> Constants.turretCenter = v,
                        () -> robot.turretSubsystem.updateTurretState(TurretSubsystem.TurretState.CENTER))
        };
    }

}
