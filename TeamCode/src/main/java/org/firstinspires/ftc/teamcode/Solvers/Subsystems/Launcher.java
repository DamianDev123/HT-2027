
package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.util.InterpLUT;
import com.seattlesolvers.solverslib.util.LUT;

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
    public static double kP = 0.003;
    public static double kS = 0.0;
    public static double shootingAngle = 75.0;
    public static double gravity = 386.09;

    public static double offsetR = 50;
    public static double hoodOffset = 0.0;

    // ==========================================
    // FLYWHEEL CALIBRATION
    // ==========================================

    InterpLUT hoodAngleLUT = new InterpLUT();

    InterpLUT wheelSpeedLUT = new InterpLUT();
    public static double velMultiplier = 1.22;
    public Launcher(){
        wheelSpeedLUT.add(21.0, 1630.0);
        wheelSpeedLUT.add(32.0, 1630.0);
        wheelSpeedLUT.add(39.0, 1630.0);
        wheelSpeedLUT.add(51.0, 1740.0);
        wheelSpeedLUT.add(56.0, 1840.0);
        wheelSpeedLUT.add(66.0, 1860.0);
        wheelSpeedLUT.add(72.0, 1880.0);
        wheelSpeedLUT.add(79.0, 2000.0);
        wheelSpeedLUT.createLUT();

        hoodAngleLUT.add(21.0, 0.7);
        hoodAngleLUT.add(32.0, 0.74);
        hoodAngleLUT.add(39.0, 0.76);
        hoodAngleLUT.add(51.0, 0.78);
        hoodAngleLUT.add(56.0, 0.78);
        hoodAngleLUT.add(66.0, 0.79);
        hoodAngleLUT.add(72.0, 0.81);
        hoodAngleLUT.add(79.0, 0.81);
        hoodAngleLUT.createLUT();
    }

    // ==========================================
    // SHOOTING WHILE MOVING
    // ==========================================

    private boolean shotOnMove = false;

    private double shotSpeed = 0;
    private double shotAcceleration = 0;
    // ==========================================
    // CONTROLLER STATE
    // ==========================================

    private double targetSpeed = 0;
    private double motorOutput = 0;

    public final BooleanSupplier isAtSpeed = () ->
            enabled &&
                    targetSpeed > 20 &&
                    Math.abs(
                            targetSpeed -
                                    -robot.launchEncoder.getCorrectedVelocity()
                    ) <= velocityTolerance;

    // ==========================================
    // HELPERS
    // ==========================================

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
        setGoal(targetSpeed, 0);
    }

    public void setGoal(
            double targetSpeed,
            double targetAcceleration
    ) {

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


    public void setShotOnMoveTarget(
            double targetSpeed,
            double targetAcceleration,
            double targetHood
    ) {

        shotOnMove = true;

        shotSpeed = targetSpeed;
        shotAcceleration = targetAcceleration;
    }

    public void clearShotOnMoveTarget() {

        shotOnMove = false;

        shotSpeed = 0;
        shotAcceleration = 0;
    }


    public void update() {

        double target = targetSpeed;

        double velocity =
                -robot.launchEncoder.getCorrectedVelocity();

        if (target <= 0) {
            motorOutput = 0;
        }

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
    public void periodic() {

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

            setGoal(manualSpeed, 0);
        }

        // Shooting while moving
        else if (shotOnMove) {

            setGoal(
                    shotSpeed,
                    shotAcceleration
            );

            hoodPos = getHoodPos(robot.getGoalDistance());

        }

        // Normal stationary shooting
        else {

            goalDistance = robot.getGoalDistance();

            speed = getFlywheelSpeed(goalDistance);

            hoodPos = getHoodPos(robot.getGoalDistance());

            setGoal(speed, 0);
        }
        // Update flywheel
        update();
    }
}
