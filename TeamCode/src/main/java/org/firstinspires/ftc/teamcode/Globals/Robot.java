package org.firstinspires.ftc.teamcode.Globals;

import androidx.annotation.NonNull;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Solvers.Subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.Solvers.Subsystems.Launcher;
import org.firstinspires.ftc.teamcode.Solvers.Subsystems.ShootingWhileMoving;
import org.firstinspires.ftc.teamcode.Solvers.Subsystems.Storage;
import org.firstinspires.ftc.teamcode.Solvers.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.helpers.Drawing;
import org.firstinspires.ftc.teamcode.helpers.SubsystemBase;

import java.util.List;
import java.util.Set;

import dev.anygeneric.blazeftc.BlazeDummyPlug;
import dev.anygeneric.blazeftc_pedro.Pedro3SingleDataLocalizer;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;
import kotlin.Unit;

@Configurable
public class Robot implements NextRobot {
    private static Robot instance;

    public Robot() {
        instance = this;
        drivetrain = new Drivetrain();
        sotm = new ShootingWhileMoving();
        turret = new Turret();
        launcher = new Launcher();
        storage = new Storage();
        subsystems = List.of(drivetrain, sotm, turret, launcher, storage);
    }

    public static Robot getInstance() {
        if (instance == null) {
            throw new IllegalStateException("NextFTC has not created the Robot instance yet.");
        }
        return instance;
    }

    // Hardware
    public Follower follower;

    public DcMotorEx launchMotor;
    public DcMotorEx launchMotor2;
    public DcMotorEx launchEncoder;

    public DcMotorEx intakeMotor;
    public DcMotorEx transferMotor;

    public DcMotorEx frontLeft;
    public DcMotorEx frontRight;
    public DcMotorEx backLeft;
    public DcMotorEx backRight;

    public NextServo turretLeft;
    public NextServo turretRight;
    public NextServo hoodServo;
    public NextServo flap;
    public NextServo gate;

    public DigitalChannel breakBeam1;

    public static double hiveOffset = 0;

    // Subsystems
    public final Launcher launcher;
    public final Turret turret;
    public final Storage storage;
    public final Drivetrain drivetrain;
    public final ShootingWhileMoving sotm;
    public final List<SubsystemBase> subsystems;

    // Other
    public Telemetry telemetry;
    public List<LynxModule> hubs;
    private HardwareMap.DeviceMapping<VoltageSensor> voltageSensor;

    public Pose[] hive = new Pose[2];
    public int hiveIndex = 0;

    public static boolean shootingWhileMovingEnabled = false;
    public static boolean autoInitialied = false;
    private volatile boolean mechanismsEnabled;

    @Override
    @NonNull
    public Set<Mechanism> getMechanisms() {
        return mechanismsEnabled ? Set.copyOf(subsystems) : Set.of();
    }

    public void disableMechanismsForUtility() {
        mechanismsEnabled = false;
    }

    public void init(HardwareMap hwMap, Telemetry telemetry) {
        BlazeDummyPlug.engageMotorAccel(hwMap);
        this.telemetry = telemetry;

        hubs = hwMap.getAll(LynxModule.class);

        launchMotor = hwMap.get(DcMotorEx.class, "Shooter");
        launchMotor2 = hwMap.get(DcMotorEx.class, "Shooter2");
        launchMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launchMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launchMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launchMotor2.setDirection(DcMotor.Direction.REVERSE);

        launchEncoder = hwMap.get(DcMotorEx.class, "br");
        launchEncoder.setDirection(DcMotor.Direction.FORWARD);

        intakeMotor = hwMap.get(DcMotorEx.class, "Intake");
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        transferMotor = hwMap.get(DcMotorEx.class, "Transfer");
        transferMotor.setDirection(DcMotor.Direction.REVERSE);
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeft = hwMap.get(DcMotorEx.class, "fl");
        frontRight = hwMap.get(DcMotorEx.class, "fr");
        backLeft = hwMap.get(DcMotorEx.class, "bl");
        backRight = hwMap.get(DcMotorEx.class, "br");

        turretLeft = new NextServo("turretServo1", 0.001);
        turretRight = new NextServo("turretServo2", 0.001);
        flap = new NextServo("Flap", 0.001);
        hoodServo = new NextServo("Hood", 0.001);
        gate = new NextServo("Gate", 0.001);

        breakBeam1 = hwMap.get(DigitalChannel.class, "transferBreakBeam");

        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hwMap);
        if (!autoInitialied) {
            initializedPoses();
        }

        voltageSensor = hwMap.voltageSensor;
        launcher.resetForOpMode();
        turret.resetForOpMode();
        storage.resetForOpMode();
        sotm.resetForOpMode();

        Drawing.init();
        Pedro3SingleDataLocalizer.setupPinpoint(
                follower,
                () -> subsystems.forEach(SubsystemBase::onNewPinpointData)
        );
        mechanismsEnabled = true;
    }

    public void onNewExHubBulkData() {
        subsystems.forEach(SubsystemBase::onNewExHubBulkData);
    }

    @Override
    public void periodic() {
        if (mechanismsEnabled && follower != null) {
            updateLoop();
        }
    }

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

    @NonNull
    public static LynxModule getExpansionHub(List<LynxModule> hubs) {
        for (LynxModule hub : hubs) {
            if (!hub.isParent()
                    && !String.valueOf(hub.getRevProductNumber()).startsWith("1")) {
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
                .orElseThrow(() -> new IllegalStateException("Control Hub not found"));
    }

    public Pose getRawPose() {
        return follower.pose();
    }

    public Pose getPose() {
        return getRawPose();
    }

    private double getDistance(Pose pose, Pose secondPose) {
        Pose minus = secondPose.minus(pose);
        return Math.hypot(minus.x(), minus.y());
    }

    public double getGoalDistance() {
        return getDistance(getPose(), getHive());
    }

    public Pose getHive() {
        Pose pose = hive[hiveIndex];
        return new Pose(pose.x(), pose.y());
    }

    public void setHive() {
        hive = Constants.redHive;
        hiveIndex = 0;
    }

    public void initializedPoses() {
        setHive();
        follower.setPose(Constants.redStartingPose);
    }

    public void updateLoop() {
        hiveIndex = getPose().y() > 70.75 ? 1 : 0;
        Drawing.drawRobot(follower.pose());
        Drawing.update();
    }
}
