package org.firstinspires.ftc.teamcode.hardware.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.wrappers.BaseSubsystem;

public class TurretSubsystem extends BaseSubsystem {

    private final ServoImplEx turretLeft, turretRight;

    private TurretState turretState;
    private double targetAngle = 0;
    private double lastPosition = -1;

    public enum TurretState {
        CENTER,
        TRACKING
    }

    public TurretSubsystem(HardwareMap hardwareMap, String turretLeft, String turretRight) {
        this.turretLeft = hardwareMap.get(ServoImplEx.class, turretLeft);
        this.turretRight = hardwareMap.get(ServoImplEx.class, turretRight);

        for (ServoImplEx servo : new ServoImplEx[]{this.turretLeft, this.turretRight}) {
            servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
            servo.setDirection(Servo.Direction.REVERSE);
        }

        this.turretState = TurretState.CENTER;

        Robot.getInstance().subsystems.add(this);
    }

    /* -------------------------------------------- COMMANDS -------------------------------------------- */
    public Command track() {
        return setTurretState(TurretState.TRACKING);
    }

    public Command center() {
        return setTurretState(TurretState.CENTER);
    }

    private Command setTurretState(TurretState state) {
        return instant(() -> updateTurretState(state)).requiring(this);
    }

    /* --------------------- STATE -------------------------------------------- */
    public void updateTurretState(TurretState state) {
        this.turretState = state;
    }

    public TurretState getTurretState() {
        return turretState;
    }

    // Degrees from the robot's front to the aim point, + = left
    private double getTrackingAngle() {
        Pose turret = Robot.getInstance().getTurretPose();
        Pose aim = Robot.getInstance().getAimPoint();
        Velocity velocity = Robot.getInstance().follower.velocity();

        double dx = aim.x() - turret.x();
        double dy = aim.y() - turret.y();
        double fieldAngle = Math.atan2(dy, dx);

        // How fast the angle to the aim point is changing as the robot drives and turns (rad/s)
        double angularVelocity = (dy * velocity.vx - dx * velocity.vy) / (dx * dx + dy * dy) - velocity.omega;

        // The servos lag behind their command, so aim where the target angle will be by the time they get there
        double lead = angularVelocity * Constants.turretVelocityLag;

        return AngleUnit.normalizeDegrees(Math.toDegrees(fieldAngle - turret.heading() + lead)) + Constants.turretTrim;
    }

    @Override
    public void updateData() {
        Robot.getInstance().data.turretState = turretState;
        Robot.getInstance().data.turretAngle = targetAngle;
    }

    @Override
    public void periodic() {
        double angle = turretState == TurretState.TRACKING ? getTrackingAngle() : 0;
        targetAngle = Range.clip(angle, Constants.turretMinAngle, Constants.turretMaxAngle);

        double position = Range.clip(Constants.turretCenter + targetAngle / Constants.turretDegreesPerServoRange, 0, 1);
        // Each servo write costs loop time, so skip changes too small for the servo to act on
        if (Math.abs(position - lastPosition) < Constants.turretWriteTolerance) return;

        turretLeft.setPosition(position);
        turretRight.setPosition(Range.clip(position + Constants.turretServoOffset, 0, 1));
        lastPosition = position;
    }

}
