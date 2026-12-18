package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.teamcode.pedro.Constants.drivetrainConfig;
import static org.firstinspires.ftc.teamcode.pedro.Constants.localizerConfig;

import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;



public class Tuning {
    // Tuners go here
    @Tuner
    public static Procedure servoTuner() {
        return new ServoTuner();
    }
}
