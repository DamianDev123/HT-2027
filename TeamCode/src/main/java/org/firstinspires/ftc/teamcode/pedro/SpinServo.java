package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@Configurable
public class SpinServo extends TuningOpMode<Void> {
    private final String name;
    public static double pos = 0.0;

    public SpinServo(String displayName, String hardwareName) {
        super(displayName, "The " + displayName.toLowerCase() + " motor will spin. The interactive diagram shows which way is forward. Click stop when you know if it is spinning forward or reversed.", true);
        this.name = hardwareName;
    }

    @SuppressWarnings("StatementWithEmptyBody")
    @Override
    protected Void runTuningOpMode() {
        Servo motor = hardwareMap.servo.get(name);
        waitForStart();
        motor.setPosition(pos);
        while (opModeIsActive()) {
            motor.setPosition(pos);
        }
        motor.setPosition(pos);
        return null;
    }
}
