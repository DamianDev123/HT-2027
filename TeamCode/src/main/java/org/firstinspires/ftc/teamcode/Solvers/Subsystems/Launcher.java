
package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import org.firstinspires.ftc.teamcode.helpers.SubsystemBase;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.teamcode.Globals.Constants;
import org.firstinspires.ftc.teamcode.Globals.Robot;

import java.util.function.BooleanSupplier;

@Configurable
public class Launcher extends SubsystemBase {

    private final Robot robot = Robot.getInstance();

    // ==========================================
    // BANG-BANG SETTINGS
    // ==========================================

    public static double velocityTolerance = 10;
    public static double maxPower = 1.0;

    public static double hoodPos = 0.8;
    public static double kV = 0.00034;

    // ==========================================
    // LAUNCHER SETTINGS
    // ==========================================

    public static double speed = 1500;
    public static double goalDistance = 0;
    public static double manualSpeed = 1500;

    public static boolean manual = false;
    public static boolean enabled = true;

    // ==========================================
    // HOOD CALIBRATION
    // ==========================================

    // Near calibration point


    public static double hoodMinPosition = 0.0;
    public static double hoodMaxPosition = 1.0;

    // ==========================================
    // FLIGHT TIME SETTINGS
    // ==========================================

    public static double shooterHeight = 6.0;
    public static double hiveHeightT = 74.0;
    public static double shootingAngle = 75.0;
    public static double gravity = 386.09;

    public static double offsetR = 0;
    public static double hoodOffset = 0.0;

    // ==========================================
    // FLYWHEEL CALIBRATION
    // ==========================================

    InterpLUT hoodAngleLUT = new InterpLUT();

    InterpLUT wheelSpeedLUT = new InterpLUT();

    public Launcher(){
        wheelSpeedLUT.add(23.0, 1650.0);
        wheelSpeedLUT.add(31.0, 1660.0);
        wheelSpeedLUT.add(43.0, 1700.0);
        wheelSpeedLUT.add(46.0, 1720.0);
        wheelSpeedLUT.add(51.0, 1800.0);
        wheelSpeedLUT.add(59.0, 1870.0);
        wheelSpeedLUT.add(64.0, 1900.0);
        wheelSpeedLUT.add(75.0, 1920.0);
        wheelSpeedLUT.add(89.0, 1980.0);
        wheelSpeedLUT.createLUT();

        hoodAngleLUT.add(23.0, 0.69);
        hoodAngleLUT.add(31.0, 0.72);
        hoodAngleLUT.add(43.0, 0.74);
        hoodAngleLUT.add(46.0, 0.755);
        hoodAngleLUT.add(51.0, 0.785);
        hoodAngleLUT.add(59.0, 0.795);
        hoodAngleLUT.add(64.0, 0.805);
        hoodAngleLUT.add(75.0, 0.815);
        hoodAngleLUT.add(89.0, 0.825);
        hoodAngleLUT.createLUT();
    }

    // ==========================================
    // SHOOTING WHILE MOVING
    // ==========================================

    // ==========================================
    // CONTROLLER STATE
    // ==========================================

    private double targetSpeed = 0;
    private double motorOutput = 0;

    public final BooleanSupplier isAtSpeed = () ->
            enabled &&
                    targetSpeed > 20 &&
                    Math.abs(
                            targetSpeed + robot.launchEncoder.getCorrectedVelocity()
                    ) <= velocityTolerance;



    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(value, max));
    }

    // ==========================================
    // FLYWHEEL SPEED
    // ==========================================

    public double getFlywheelSpeed(double distance) {

        if (distance <= 0 ||
                Double.isNaN(distance) ||
                Double.isInfinite(distance)) {
            return 0;
        }


        double flywheelSpeed =
                wheelSpeedLUT.get(distance)+offsetR;

        return Math.min(
                flywheelSpeed,
                Constants.LAUNCHER_MAX_VELOCITY
        );
    }

    public double getHoodPos(double distance) {

        if (Double.isNaN(distance) ||
                Double.isInfinite(distance)) {
            return 0.7;
        }


        // Clamp distance to calibration range
        return hoodAngleLUT.get(distance)-hoodOffset;
    }
    public double calculateFlightTime(double distance) {

        double heightDisplacement =
                hiveHeightT - shooterHeight;

        double angle = Math.toRadians(shootingAngle);

        double term =
                distance * Math.tan(angle) - heightDisplacement;

        double tSquared =
                (2.0 / gravity) * term;

        if (tSquared <= 0 ||
                Double.isNaN(tSquared) ||
                Double.isInfinite(tSquared)) {
            return 0;
        }

        return Math.sqrt(tSquared);
    }

    // ==========================================
    // SET GOAL
    // ==========================================

    public void setGoal(double targetSpeed) {
        this.targetSpeed = Math.max(
                Constants.LAUNCHER_MIN_VELOCITY,
                Math.min(
                        Math.abs(targetSpeed),
                        Constants.LAUNCHER_MAX_VELOCITY
                )
        );
    }

    // ==========================================
    // SHOT ON MOVE
    // ==========================================




    public void update() {

        double target = targetSpeed;

        double velocity =
                -robot.launchEncoder.getCorrectedVelocity();

        if (target <= 0) {
            motorOutput = 0;
        } else if (velocity < target) {
            motorOutput = maxPower;
        }

        else {
            motorOutput = kV * target*0.5;
        }


        robot.launchMotor.set(-motorOutput);

        // Telemetry

        PanelsTelemetry.INSTANCE.getTelemetry()
                .addData("Speed", velocity);

        PanelsTelemetry.INSTANCE.getTelemetry()
                .addData("Target", target);

        PanelsTelemetry.INSTANCE.getTelemetry()
                .addData("Error", target - velocity);

        PanelsTelemetry.INSTANCE.getTelemetry()
                .addData("Power", -motorOutput);

        PanelsTelemetry.INSTANCE.getTelemetry()
                .addData("Dist", robot.getGoalDistance());

        PanelsTelemetry.INSTANCE.getTelemetry()
                .addData("Hood Position", hoodPos);

        PanelsTelemetry.INSTANCE.getTelemetry()
                .addData("At Speed", isAtSpeed.getAsBoolean());

        PanelsTelemetry.INSTANCE.getTelemetry().update();
    }

    // ==========================================
    // PERIODIC
    // ==========================================

    @Override
    public void onNewExHubBulkData() {

        robot.hoodServo.set(
                clamp(hoodPos, hoodMinPosition, hoodMaxPosition)
        );

        if (!enabled) {

            targetSpeed = 0;
            motorOutput = 0;

            robot.launchMotor.set(0);

            return;
        }


        // Manual mode
        else if (manual) {

            setGoal(manualSpeed);
        }

        // Shooting while moving
        else if (Robot.shootingWhileMovingEnabled) {

            setGoal(ShootingWhileMoving.getFlywheelTicks());

            hoodPos = getHoodPos(ShootingWhileMoving.getHoodAngle());

        }

        // Normal stationary shooting
        else {

            goalDistance = robot.getGoalDistance();

            speed = getFlywheelSpeed(goalDistance);

            hoodPos = getHoodPos(robot.getGoalDistance());

            setGoal(speed);
        }
        // Update flywheel
        update();
    }
}
