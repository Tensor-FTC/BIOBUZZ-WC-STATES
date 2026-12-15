package org.firstinspires.ftc.teamcode.hardware.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.wrappers.BaseSubsystem;

public class TransferSubsystem extends BaseSubsystem {

    private final DcMotorEx transferMotor;
    private final Servo blocker;

    private TransferState transferState;
    private BlockerState blockerState;

    public enum TransferState {
        FEED,
        REVERSE,
        STOP
    }

    public enum BlockerState {
        OPEN,
        CLOSED
    }

    public TransferSubsystem(HardwareMap hardwareMap, String transfer, String blocker) {
        this.transferMotor = hardwareMap.get(DcMotorEx.class, transfer);
        this.transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this.blocker = hardwareMap.get(Servo.class, blocker);

        this.transferState = TransferState.STOP;
        this.blockerState = BlockerState.CLOSED;

        Robot.getInstance().subsystems.add(this);
    }

    /* ------------------------------------ COMMANDS -------------------------------------------- */
    public Command feed() {
        return setTransferState(TransferState.FEED);
    }

    public Command reverse() {
        return setTransferState(TransferState.REVERSE);
    }

    public Command stop() {
        return setTransferState(TransferState.STOP);
    }

    public Command openBlocker() {
        return setBlockerState(BlockerState.OPEN);
    }

    public Command closeBlocker() {
        return setBlockerState(BlockerState.CLOSED);
    }

    private Command setTransferState(TransferState state) {
        return instant(() -> updateTransferState(state)).requiring(this);
    }

    private Command setBlockerState(BlockerState state) {
        return instant(() -> updateBlockerState(state)).requiring(this);
    }

    /* ---------------------------------- STATE -------------------------------------------- */

    public void updateTransferState(TransferState state) {
        this.transferState = state;
    }
    public void updateBlockerState(BlockerState state) {
        this.blockerState = state;
    }
    private double getTransferStatePower(TransferState state) {
        switch (state) {
            case FEED:
                return Constants.transferFeedPower;
            case REVERSE:
                return Constants.transferReversePower;
            default:
                return 0;
        }
    }

    private double getBlockerStatePosition(BlockerState state) {
        switch (state) {
            case OPEN:
                return Constants.blockerOpen;
            default:
                return Constants.blockerClosed;
        }
    }
    public TransferState getTransferState() {
        return transferState;
    }

    public BlockerState getBlockerState() {
        return blockerState;
    }

    @Override
    public void updateData() {
        Robot.getInstance().data.transferState = transferState;
        Robot.getInstance().data.blockerState = blockerState;
    }

    @Override
    public void periodic() {
        transferMotor.setPower(getTransferStatePower(transferState));
        blocker.setPosition(getBlockerStatePosition(blockerState));
    }

}
