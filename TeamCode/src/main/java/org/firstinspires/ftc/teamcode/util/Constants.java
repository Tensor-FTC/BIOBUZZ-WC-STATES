package org.firstinspires.ftc.teamcode.util;

import com.acmerobotics.dashboard.config.Config;

@Config
public class Constants {

    /* -------------------------------------------- DRIVE CONSTANTS -------------------------------------------- */

    public static boolean robotCentric = false;


    /* -------------------------------------------- INTAKE CONSTANTS -------------------------------------------- */

    public static double intakeInPower = 1.0;
    public static double intakeOutPower = -0.75;

    public static double intakePivotDown = 0.2;
    public static double intakePivotUp = 0.7;

    public static boolean ballSensorDetectedState = true;
    public static double intakeFullTime = 200;


    /* -------------------------------------------- TRANSFER CONSTANTS -------------------------------------------- */

    public static double transferFeedPower = 1.0;
    public static double transferReversePower = -0.75;

    public static double blockerOpen = 0.578;
    public static double blockerClosed = 0.2;


    /* -------------------------------------------- FLOWER CONSTANTS -------------------------------------------- */

    public static double flowerUp = 0.74;
    public static double flowerDown = 0.3;


    /* -------------------------------------------- SHOOTER CONSTANTS -------------------------------------------- */

    // Distance (inches, turret to goal) -> flywheel velocity (ticks/s) and hood position
    public static double[] shooterDistances = {30, 36, 42, 48, 54, 60, 66};
    public static double[] shooterVelocities = {1405, 1435, 1455, 1475, 1550, 1560, 1580};
    public static double[] hoodPositions = {0.25, 0.31, 0.37, 0.42, 0.46, 0.60, 0.66};

    public static double shooterP = 0.00704;
    public static double shooterI = 0;
    public static double shooterD = 0;
    public static double shooterF = 0.000391;
    public static double shooterS = 0.0695;

    // Full power while this far under the target; 0 turns bang-bang off
    public static double shooterBangBangThreshold = 150;
    public static double shooterVelocityTolerance = 40;
    public static double nominalVoltage = 12;

    public static double hoodMin = 0.215;
    public static double hoodMax = 0.797;


    /* -------------------------------------------- TURRET CONSTANTS -------------------------------------------- */

    public static double turretCenter = 0.5;
    // Turret degrees moved when the servos sweep their full 0 to 1 range
    public static double turretDegreesPerServoRange = 224.8;
    public static double turretMinAngle = -80;
    public static double turretMaxAngle = 80;
    public static double turretOffsetX = -0.605;
    public static double turretTrim = 0;
    // Right servo position minus left at the same angle: raise until the two stop buzzing against each other
    public static double turretServoOffset = 0;
    public static double turretWriteTolerance = 0.0005;
    // Seconds the turret trails its command; tune up until it stops lagging behind the goal while turning
    public static double turretVelocityLag = 0.067;


    /* -------------------------------------------- SHOOTING CONSTANTS -------------------------------------------- */

    public static double shotReadyTimeout = 2000;
    public static double blockerOpenTime = 300;
    public static double shootTime = 1000;
    // Average horizontal ball speed in inches per second; 0 turns off shooting on the move
    public static double ballSpeed = 150;

}
