package org.firstinspires.ftc.teamcode.opmode.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

public class AutonomousMethods {

    public static Pose pose(double x, double y, double degrees) {
        return new Pose(x, y, Math.toRadians(degrees));
    }

    public static Path buildPath(Pose start, Pose end) {
        return Paths.line(start, end).heading(Interpolator.linear(start, end));
    }

    public static Path buildCurve(Pose start, Pose control, Pose end) {
        return Paths.curve(start, control, end).heading(Interpolator.linear(start, end));
    }

    public static Path buildCurve(Pose start, Pose control1, Pose control2, Pose end) {
        return Paths.curve(start, control1, control2, end).heading(Interpolator.linear(start, end));
    }

}
