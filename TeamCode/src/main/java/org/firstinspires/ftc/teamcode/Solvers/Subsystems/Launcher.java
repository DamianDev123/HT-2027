
package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import static org.firstinspires.ftc.teamcode.Solvers.Constants.LauncherConstants.*;

import com.bylazar.telemetry.PanelsTelemetry;
import org.firstinspires.ftc.teamcode.helpers.SubsystemBase;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.teamcode.Globals.Robot;

import java.util.function.BooleanSupplier;

public class Launcher extends SubsystemBase {

    private final Robot robot = Robot.getInstance();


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

    private volatile double targetSpeed = 0;
    private volatile double motorOutput = 0;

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
                LAUNCHER_MAX_VELOCITY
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
                LAUNCHER_MIN_VELOCITY,
                Math.min(
                        Math.abs(targetSpeed),
                        LAUNCHER_MAX_VELOCITY
                )
        );
    }

    // ==========================================
    // SHOT ON MOVE
    // ==========================================

    

    @Override
    public void periodic() {
        if (!enabled) {
            targetSpeed = 0;
            motorOutput = 0;
            return;
        }

        if (manual) {
            setGoal(manualSpeed);
        } else if (Robot.shootingWhileMovingEnabled) {
            setGoal(ShootingWhileMoving.getFlywheelTicks());
            hoodPos = getHoodPos(ShootingWhileMoving.getHoodAngle());
        } else {
            goalDistance = robot.getGoalDistance();
            speed = getFlywheelSpeed(goalDistance);
            hoodPos = getHoodPos(goalDistance);
            setGoal(speed);
        }

        double velocity = -robot.launchEncoder.getCorrectedVelocity();
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Speed", velocity);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Target", targetSpeed);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Error", targetSpeed - velocity);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Power", -motorOutput);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Dist", goalDistance);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Hood Position", hoodPos);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("At Speed", isAtSpeed.getAsBoolean());
        PanelsTelemetry.INSTANCE.getTelemetry().update();
    }

    @Override
    public void onNewExHubBulkData() {
        robot.hoodServo.set(clamp(hoodPos, hoodMinPosition, hoodMaxPosition));
        double target = targetSpeed;
        double velocity = -robot.launchEncoder.getCorrectedVelocity();

        if (!enabled || target <= 0) {
            motorOutput = 0;
        } else if (velocity < target) {
            motorOutput = maxPower;
        } else {
            motorOutput = kV * target * 0.5;
        }

        robot.launchMotor.set(-motorOutput);
    }
}
