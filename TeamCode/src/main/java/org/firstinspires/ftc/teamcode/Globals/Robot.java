
package org.firstinspires.ftc.teamcode.Globals;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.motors.MotorGroup;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import androidx.annotation.NonNull;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Solvers.Subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.Solvers.Subsystems.Launcher;
import org.firstinspires.ftc.teamcode.Solvers.Subsystems.ShootingWhileMoving;
import org.firstinspires.ftc.teamcode.Solvers.Subsystems.Storage;
import org.firstinspires.ftc.teamcode.Solvers.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.helpers.Drawing;
import org.firstinspires.ftc.teamcode.helpers.SubsystemBase;

import java.util.List;

import dev.anygeneric.blazeftc.BlazeDummyPlug;
import dev.anygeneric.blazeftc.Hub;
import dev.anygeneric.blazeftc_pedro.Pedro3SingleDataLocalizer;
import kotlin.Unit;

@Configurable
public class Robot extends com.seattlesolvers.solverslib.command.Robot {

    private static final Robot instance = new Robot();

    public static Robot getInstance() {
        return instance;
    }
    public static boolean blazeFTC = false;

    // ---------------- HARDWARE ----------------

    public Follower follower;

    public MotorGroup launchMotor;
    public Motor.Encoder launchEncoder;

    public MotorEx intakeMotor;
    public MotorEx transferMotor;

    // Turret servos
    public ServoEx turretLeft;
    public ServoEx turretRight;

    public ServoEx hoodServo;
    public ServoEx flap;
    public ServoEx gate;

    public DigitalChannel breakBeam1;

    public static double hiveOffset = 0;

    // ---------------- SUBSYSTEMS ----------------

    public Launcher launcher;
    public Turret turret;
    public Storage storage;
    public Drivetrain drivetrain;

    public ShootingWhileMoving sotm;
    public List<SubsystemBase> subsystems;


    // ---------------- OTHER ----------------

    public Telemetry telemetry;

    public List<LynxModule> hubs;

    HardwareMap.DeviceMapping<VoltageSensor> voltageSensor;

    public Pose[] hive = new Pose[2];
    public int hiveIndex = 0;

    // ---------------- SOTM ----------------

    public static boolean shootingWhileMovingEnabled = true;
    public static boolean autoInitialied = false;

    // ---------------- INITIALIZATION ----------------

    public void init(HardwareMap hwMap, Telemetry telemetry) {
        // Drop subsystems and commands left over from the last opmode, or they keep running too
        CommandScheduler.getInstance().reset();
        if(blazeFTC){
            BlazeDummyPlug.initializeBlazeFTC(hwMap);
            BlazeDummyPlug.engageMotorAccel(hwMap);
        }
        this.telemetry = telemetry;
        if(blazeFTC)
            BlazeDummyPlug.engageBulkReadAcceleration(hwMap, Hub.ExHub, 1, () -> { subsystems.forEach(SubsystemBase::onNewExHubBulkData); return Unit.INSTANCE; });
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hwMap);
        if(blazeFTC)
            Pedro3SingleDataLocalizer.setupPinpoint(follower, () -> subsystems.forEach(SubsystemBase::onNewPinpointData));

        if(!autoInitialied)
            initializedPoses();

        hubs = hwMap.getAll(LynxModule.class);


        // Enable MANUAL bulk caching mode for ALL hubs
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // ---------------- MOTORS ----------------

        launchMotor = new MotorGroup(new MotorEx(hwMap, "Shooter")
                .setCachingTolerance(0.01),new MotorEx(hwMap, "Shooter2")
                .setCachingTolerance(0.01).setInverted(true));

        launchMotor.setRunMode(Motor.RunMode.RawPower);

        launchMotor.setZeroPowerBehavior(
                Motor.ZeroPowerBehavior.FLOAT
        );

        launchEncoder = new Motor(hwMap, "br").encoder;

        launchEncoder.setDirection(Motor.Direction.FORWARD);

        intakeMotor = new MotorEx(hwMap, "Intake")
                .setCachingTolerance(0.01);

        transferMotor = new MotorEx(hwMap, "Transfer")
                .setCachingTolerance(0.01);

        intakeMotor.setInverted(true);

        intakeMotor.setZeroPowerBehavior(
                Motor.ZeroPowerBehavior.BRAKE
        );

        transferMotor.setInverted(true);

        transferMotor.setRunMode(Motor.RunMode.RawPower);

        transferMotor.setZeroPowerBehavior(
                Motor.ZeroPowerBehavior.BRAKE
        );

        // ---------------- SERVOS ----------------

        turretLeft = new ServoEx(hwMap, "turretServo1")
                .setCachingTolerance(0.001)
                .setPwm(new PwmControl.PwmRange(500, 2500));

        turretRight = new ServoEx(hwMap, "turretServo2")
                .setCachingTolerance(0.001)
                .setPwm(new PwmControl.PwmRange(500, 2500));


        flap = new ServoEx(hwMap, "Flap")
                .setCachingTolerance(0.001);

        hoodServo = new ServoEx(hwMap, "Hood")
                .setCachingTolerance(0.001)
                .setPwm(new PwmControl.PwmRange(500, 2500));


        gate = new ServoEx(hwMap, "Gate")
                .setCachingTolerance(0.001);

        // ---------------- DIGITAL INPUTS ----------------

        breakBeam1 = hwMap.get(
                DigitalChannel.class,
                "transferBreakBeam"
        );

        // ---------------- SUBSYSTEMS ----------------

        // Subsystems run in the order they're created. sotm goes first so the turret and
        // launcher use this loop's shot instead of the last one
        sotm = new ShootingWhileMoving(hwMap);

        launcher = new Launcher();

        turret = new Turret();

        storage = new Storage();

        drivetrain = new Drivetrain();

        voltageSensor = hwMap.voltageSensor;
        subsystems = List.of(drivetrain, sotm, turret, launcher, storage);
        Drawing.init();
    }

    // ---------------- BATTERY ----------------

    public double getBatteryVoltage() {

        double result = Double.POSITIVE_INFINITY;

        for (VoltageSensor sensor : voltageSensor) {

            double voltage = sensor.getVoltage();

            if (voltage > 0) {
                result = Math.min(result, voltage);
            }
        }

        return result == Double.POSITIVE_INFINITY ? 12.0 : result;
    }

    // ---------------- HUBS ----------------

    @NonNull
    public static LynxModule getExpansionHub(List<LynxModule> hubs) {

        for (LynxModule hub : hubs) {

            if (!hub.isParent()
                    && !String.valueOf(hub.getRevProductNumber())
                    .startsWith("1")) {

                return hub;
            }
        }

        throw new IllegalStateException("Expansion Hub not found");
    }

    @NonNull
    public static LynxModule getControlHub(HardwareMap hardwareMap) {

        return hardwareMap.getAll(LynxModule.class)
                .stream()
                .filter(LynxModule::isParent)
                .findFirst()
                .orElseThrow(
                        () -> new IllegalStateException(
                                "Control Hub not found"
                        )
                );
    }

    // ---------------- POSE ----------------

    public Pose getRawPose() {
        return follower.pose();
    }

    /**
     * Returns the predicted pose at projectile arrival time.
     */
    public Pose getPose() {

        //if (sotm == null) {
            return getRawPose();
        //}

    }

    private double getDistance(Pose pose, Pose secondPose) {

        Pose minus = secondPose.minus(pose);

        return Math.hypot(minus.x(), minus.y());
    }

    public double getGoalDistance() {
        return getDistance(getPose(), getHive());
    }

    // ---------------- HIVE ----------------

    public Pose getHive() {

        Pose p = hive[hiveIndex];

        return new Pose(
                p.x(),
                p.y()
        );
    }

    public void setHive() {
        hive = Constants.redHive;
        hiveIndex = 0;
    }

    public void initializedPoses() {

        setHive();

        follower.setPose(Constants.redStartingPose);
    }



    /**
     * Calculates and applies the current SOTM shot solution.
     */

    // ---------------- MAIN LOOP ----------------

    public void updateLoop() {

        // Clear hardware cache
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }

        hiveIndex = (getPose().y() > 70.75) ? 1 : 0;

        if(!blazeFTC){
            subsystems.forEach(SubsystemBase::onNewExHubBulkData);
            follower.update();
        }
        // Drawing
        Drawing.drawRobot(follower.pose());
        Drawing.update();
    }

}
