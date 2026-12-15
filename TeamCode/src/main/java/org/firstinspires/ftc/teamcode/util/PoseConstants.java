package org.firstinspires.ftc.teamcode.util;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;

@Config
public class PoseConstants {

    public static double FIELD_CENTER = 70.75;

    // Goals are named by the half of the field (audience or rear) they open toward
    public static class Goal {
        public static Pose redAudience = new Pose(58, 54.98);
        public static Pose redRear = new Pose(58, 86.52);
        public static Pose blueAudience = new Pose(83.5, 54.98);
        public static Pose blueRear = new Pose(83.5, 86.52);
    }

}
