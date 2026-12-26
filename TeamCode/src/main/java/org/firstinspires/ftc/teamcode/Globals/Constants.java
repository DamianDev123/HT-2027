package org.firstinspires.ftc.teamcode.Globals;

import com.pedropathing.math.Pose;

//import com.acmerobotics.dashboard.config.Config;
public class Constants {
    public static final double LAUNCHER_MIN_VELOCITY = 1000;
    public static Pose redStartingPose = new Pose(34,9, Math.PI/2);
    public static String ALLIANCE_COLOR = "RED";
    public static double LAUNCHER_MAX_VELOCITY = 2500; // Ticks/second
    public static final double FIELD_SIZE = 141.5;

    public static Pose[] redHive = new Pose[] {new Pose(58,50                                                                                   ),new Pose(58,FIELD_SIZE-50.0)};
}
