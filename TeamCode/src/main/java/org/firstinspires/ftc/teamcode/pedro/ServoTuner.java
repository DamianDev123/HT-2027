package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.tuning.autotune.Display;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

public class ServoTuner extends Procedure {


    public ServoTuner() {
        super("Servo Tuner", "A procedure to tune Servo.");
    }

    @Override
    public void run() throws InterruptedException {
        Inputs servoNames = inputs("Servo Names", "Enter the names in HardwareMap of your Servo");
        Inputs.Field<String> frontLeftName = servoNames.s("S1");
        awaitInputs(servoNames);
        testMotor(frontLeftName.get(),frontLeftName.get());
    }
    private void testMotor(String displayName, String hardwareName) throws InterruptedException {
        final boolean[] correctMotor = new boolean[1];

        runOpMode(new SpinServo(displayName, hardwareName));
    }

}
