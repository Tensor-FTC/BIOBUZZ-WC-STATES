package org.firstinspires.ftc.teamcode.hardware.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.wrappers.BaseSubsystem;

public class IntakeSubsystem extends BaseSubsystem {

    private final DcMotorEx intakeMotor;
    private final DigitalChannel ballSensor;
    private final Servo intakePivot;

    private final ElapsedTime ballSeenTimer = new ElapsedTime();

    private IntakeState intakeState;
    private PivotState pivotState;

    public enum IntakeState {
        IN,
        OUT,
        STOP
    }

    public enum PivotState {
        DOWN,
        UP
    }

    public IntakeSubsystem(HardwareMap hardwareMap, String intake, String ballSensor, String intakePivot) {
        this.intakeMotor = hardwareMap.get(DcMotorEx.class, intake);
        this.ballSensor = hardwareMap.get(DigitalChannel.class, ballSensor);
        this.ballSensor.setMode(DigitalChannel.Mode.INPUT);
        this.intakePivot = hardwareMap.get(Servo.class, intakePivot);

        this.intakeState = IntakeState.STOP;
        this.pivotState = PivotState.UP;

        Robot.getInstance().subsystems.add(this);
    }

    /* -------------------------------------------- COMMANDS -------------------------------------------- */

    public Command run() {
        return setIntakeState(IntakeState.IN);
    }

    public Command reverse() {
        return setIntakeState(IntakeState.OUT);
    }

    public Command stop() {
        return setIntakeState(IntakeState.STOP);
    }

    public Command deploy() {
        return sequential(setPivotState(PivotState.DOWN), run());
    }

    public Command stow() {
        return sequential(stop(), setPivotState(PivotState.UP));
    }

    public Command intakeUntilFull() {
        return sequential(
                deploy(),
                waitUntil(this::isFull),
                stow()
        );
    }

    private Command setIntakeState(IntakeState state) {
        return instant(() -> updateIntakeState(state)).requiring(this);
    }

    private Command setPivotState(PivotState state) {
        return instant(() -> updatePivotState(state)).requiring(this);
    }

    /* -------------------------------------------- STATE -------------------------------------------- */

    public void updateIntakeState(IntakeState state) {
        this.intakeState = state;
    }

    public void updatePivotState(PivotState state) {
        this.pivotState = state;
    }

    private double getIntakeStatePower(IntakeState state) {
        switch (state) {
            case IN:
                return Constants.intakeInPower;
            case OUT:
                return Constants.intakeOutPower;
            default:
                return 0;
        }
    }

    private double getPivotStatePosition(PivotState state) {
        switch (state) {
            case DOWN:
                return Constants.intakePivotDown;
            default:
                return Constants.intakePivotUp;
        }
    }

    public IntakeState getIntakeState() {
        return intakeState;
    }

    public PivotState getPivotState() {
        return pivotState;
    }

    public boolean isFull() {
        return ballDetected() && ballSeenTimer.milliseconds() > Constants.intakeFullTime;
    }

    private boolean ballDetected() {
        return ballSensor.getState() == Constants.ballSensorDetectedState;
    }

    @Override
    public void updateData() {
        Robot.getInstance().data.intakeState = intakeState;
        Robot.getInstance().data.intakePivotState = pivotState;
        Robot.getInstance().data.intakeFull = isFull();
    }

    @Override
    public void periodic() {
        if (!ballDetected()) ballSeenTimer.reset();

        intakeMotor.setPower(getIntakeStatePower(intakeState));
        intakePivot.setPosition(getPivotStatePosition(pivotState));
    }

}
