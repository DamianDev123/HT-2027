package org.firstinspires.ftc.teamcode.Solvers.Opmodes;

import static org.firstinspires.ftc.teamcode.Globals.Constants.*;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.Globals.Robot;

import java.util.function.BooleanSupplier;

import dev.anygeneric.blazeftc.BlazeDummyPlug;

@TeleOp
public class gameTele extends OpMode {
    Follower follower;
    boolean initalized = false;
    private final Robot robot = Robot.getInstance();

    Pose bottomLeft = new Pose(RobotHeight/2, 141.5-(RobotWidth/2), Math.toRadians(0));
    Pose Hive = new Pose(42, 71, Math.toRadians(0));
    Pose topLeft = new Pose(135,135, Math.toRadians(-90));
    Pose topRight = new Pose(139.5,11.8, Math.toRadians(90));
    Pose flowerLeft = new Pose(62.5,133, Math.toRadians(-90));
    Pose flowerRight = new Pose(111,10.5, Math.toRadians(90));
    GamepadEx gm1;
    @Override
    public void init() {
        robot.init(hardwareMap,telemetry);
        gm1 = new GamepadEx(gamepad1);
        gm1.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenReleased(robot.storage.actuateFlap);
        follower = robot.follower;
        robot.storage.FlapUp().initialize();
        robot.turret.InitTurret().initialize();
        hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint").recalibrateIMU();
    }
    public final BooleanSupplier gamepadLeftTrigger = () ->
            gm1.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER)<0.2;
    public final BooleanSupplier gamepadRightTrigger = () ->
            gm1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER)<0.2;
    public final BooleanSupplier gamepadRightBumper = () ->
            gm1.getButton(GamepadKeys.Button.RIGHT_BUMPER);

    @Override
    public void loop() {
        CommandScheduler.getInstance().run();
        if(gamepad1.dpad_down) follower.setPose(bottomLeft);
        if(gamepad1.dpad_up) follower.setPose(Hive);
        if (gamepad1.dpad_left) follower.setPose(topLeft);
        if (gamepad1.dpad_right) follower.setPose(topRight);

        if (gm1.getButton(GamepadKeys.Button.A)) follower.setPose(flowerLeft);
        if (gm1.getButton(GamepadKeys.Button.B)) follower.setPose(flowerRight);

        if(gm1.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER)>0.2) robot.schedule(robot.storage.shootCommand(gamepadLeftTrigger));
        if(gm1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER)>0.2) robot.schedule(robot.storage.intakeCommand(gamepadRightTrigger));
        if(gm1.getButton(GamepadKeys.Button.RIGHT_BUMPER)) robot.schedule(robot.storage.OutakeCommand(gamepadRightBumper));

        double forward = gm1.getLeftY();
        double lateral = -gm1.getLeftX();
        double turn = -gm1.getRightX();
        robot.drivetrain.move(forward,lateral,turn);
        robot.updateLoop();
    }

    @Override
    public void stop() {
        Robot.autoInitialied = false;
        if(Robot.blazeFTC)
            BlazeDummyPlug.closeBlazeFTC();
    }
}
