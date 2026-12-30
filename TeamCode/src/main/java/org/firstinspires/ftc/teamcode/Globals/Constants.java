package org.firstinspires.ftc.teamcode.Globals;

import com.pedropathing.math.Pose;

//import com.acmerobotics.dashboard.config.Config;
public class Constants {
    public static Pose redStartingPose = new Pose(54.8581, 7.835, Math.PI);
    public static String ALLIANCE_COLOR = "RED";
    public static final double FIELD_SIZE = 144;
    public static double RobotWidth = 17;
    public static double RobotHeight = 17;


    public static Pose flowerLeft = new Pose(62.5,133, Math.toRadians(-90));
    public static Pose flowerRight = new Pose(111,10.5, Math.toRadians(90));

    public static Pose[] redHive = new Pose[] {new Pose(58,54),new Pose(58,92)};
}
