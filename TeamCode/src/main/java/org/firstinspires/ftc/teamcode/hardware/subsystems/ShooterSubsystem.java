package org.firstinspires.ftc.teamcode.hardware.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.wrappers.BaseSubsystem;

import smile.interpolation.Interpolation;
import smile.interpolation.LinearInterpolation;

public class ShooterSubsystem extends BaseSubsystem {

    private final DcMotorEx shooter1, shooter2;
    private final Servo hood;
    private final VoltageSensor voltageSensor;

    private final Interpolation velocityTable;
    private final Interpolation hoodTable;

    private final ElapsedTime pidTimer = new ElapsedTime();
    private double integral = 0;
    private double lastError = 0;
    private ShooterState shooterState;
    private double targetVelocity = 0;
    private double hoodPosition = 0;
    private double power = 0;

    private double manualVelocity = Double.NaN;
    private double testPower1 = Double.NaN, testPower2 = Double.NaN;

    public enum ShooterState {
        ON,
        OFF
    }

    public ShooterSubsystem(HardwareMap hardwareMap, String shooter1, String shooter2, String hood) {
        this.shooter1 = hardwareMap.get(DcMotorEx.class, shooter1);
        this.shooter2 = hardwareMap.get(DcMotorEx.class, shooter2);
        this.shooter2.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotorEx motor : new DcMotorEx[]{this.shooter1, this.shooter2}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        this.hood = hardwareMap.get(Servo.class, hood);
        this.voltageSensor = hardwareMap.voltageSensor.iterator().next();

        this.velocityTable = new LinearInterpolation(Constants.shooterDistances, Constants.shooterVelocities);
        this.hoodTable = new LinearInterpolation(Constants.shooterDistances, Constants.hoodPositions);

        this.shooterState = ShooterState.OFF;

        Robot.getInstance().subsystems.add(this);
    }

    /* -------------------------------------------- COMMANDS -------------------------------------------- */

    public Command on() {
        return setShooterState(ShooterState.ON);
    }

    public Command off() {
        return setShooterState(ShooterState.OFF);
    }

    public Command toggle() {
        return instant(() -> updateShooterState(shooterState == ShooterState.ON ? ShooterState.OFF : ShooterState.ON))
                .requiring(this);
    }

    private Command setShooterState(ShooterState state) {
        return instant(() -> updateShooterState(state)).requiring(this);
    }

    /* ----------------------------------------- STATE -------------------------------------------- */

    @Override
    public void updateData() {
        Robot.getInstance().data.shooterState = shooterState;
        Robot.getInstance().data.shooterVelocity = getVelocity();
        Robot.getInstance().data.shooterTargetVelocity = targetVelocity;
        Robot.getInstance().data.shooterPower = power;
        Robot.getInstance().data.hoodPosition = hoodPosition;
    }

    public void updateShooterState(ShooterState state) {
        this.shooterState = state;
    }

    public ShooterState getShooterState() {
        return shooterState;
    }

    // Only shooter1 has an encoder
    public double getVelocity() {
        return shooter1.getVelocity();
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public double getPower() {
        return power;
    }

    public double getVoltage() {
        return voltageSensor.getVoltage();
    }

    public boolean isReady() {
        return shooterState == ShooterState.ON
                && Math.abs(targetVelocity - getVelocity()) < Constants.shooterVelocityTolerance;
    }

    public void setManualVelocity(double velocity) {
        manualVelocity = velocity;
    }
    public void setTestPower(double power1, double power2) {
        testPower1 = power1;
        testPower2 = power2;
    }

    private double calculatePower() {
        double error = targetVelocity - getVelocity();
        double dt = pidTimer.seconds();
        pidTimer.reset();
        if (Constants.shooterBangBangThreshold > 0 && error > Constants.shooterBangBangThreshold) {
            integral = 0;
            lastError = error;
            return 1;
        }
        integral += error * dt;
        double derivative = dt > 0 ? (error - lastError) / dt : 0;
        lastError = error;
        double output = Constants.shooterS
                + Constants.shooterF * targetVelocity
                + Constants.shooterP * error
                + Constants.shooterI * integral
                + Constants.shooterD * derivative;

        return Range.clip(output * Constants.nominalVoltage / voltageSensor.getVoltage(), 0, 1);
    }

    @Override
    public void periodic() {
        double[] distances = Constants.shooterDistances;
        double distance = Range.clip(Robot.getInstance().getGoalDistance(), distances[0], distances[distances.length - 1]);
        hoodPosition = Range.clip(hoodTable.interpolate(distance), Constants.hoodMin, Constants.hoodMax);
        hood.setPosition(hoodPosition);
        if (shooterState == ShooterState.ON) {
            targetVelocity = Double.isNaN(manualVelocity) ? velocityTable.interpolate(distance) : manualVelocity;
            power = calculatePower();
        } else {
            targetVelocity = 0;
            integral = 0;
            power = 0;
        }

        if (!Double.isNaN(testPower1)) {
            power = testPower1;
            shooter1.setPower(testPower1);
            shooter2.setPower(testPower2);
            return;
        }

        shooter1.setPower(power);
        shooter2.setPower(power);
    }

}
