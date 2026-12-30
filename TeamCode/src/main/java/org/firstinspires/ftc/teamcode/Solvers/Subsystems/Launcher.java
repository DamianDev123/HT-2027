
package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import static org.firstinspires.ftc.teamcode.Solvers.Constants.LauncherConstants.*;

import com.bylazar.telemetry.PanelsTelemetry;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.teamcode.helpers.ShotPhysics;
import org.firstinspires.ftc.teamcode.helpers.SubsystemBase;

import org.firstinspires.ftc.teamcode.Globals.Robot;

import java.util.function.BooleanSupplier;

public class Launcher extends SubsystemBase {

    private final Robot robot = Robot.getInstance();


    // Older hand-tuned values, as distance: ticks/s
    // 23: 1650, 31: 1660, 43: 1700, 46: 1720, 51: 1800, 59: 1870, 64: 1900, 75: 1920, 89: 1980
    // As distance: hood servo position
    // 23: 0.69, 31: 0.72, 43: 0.74, 46: 0.755, 51: 0.785, 59: 0.795, 64: 0.805, 75: 0.815, 89: 0.825
    // As distance: flight time (s)
    // 20: 0.40, 32: 0.41, 44: 0.51, 56: 0.66, 68: 0.78

    // ==========================================
    // SHOOTING WHILE MOVING
    // ==========================================

    // ==========================================
    // CONTROLLER STATE
    // ==========================================

    private volatile double targetSpeed = 0;
    private volatile double motorOutput = 0;

    private double integralPower = 0;
    private double lastVelocity = 0;
    private long lastPidTime = 0;
    InterpLUT wheelSpeedLUT = new InterpLUT();

    public Launcher(){

        wheelSpeedLUT.add(18.0+8.0, 1560.0);
        wheelSpeedLUT.add(31.0+8.0, 1600.0);
        wheelSpeedLUT.add(45.0+8.0, 1650.0);
        wheelSpeedLUT.add(51.0+8.0, 1700.0);
        wheelSpeedLUT.add(66.0+12.0, 1860.0);
        wheelSpeedLUT.add(92.0, 1920.0);
        wheelSpeedLUT.createLUT();
    }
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


        double flywheelSpeed = wheelSpeedLUT.get(distance);

        return Math.min(
                flywheelSpeed,
                LAUNCHER_MAX_VELOCITY
        );
    }

    /** Best launch angle above horizontal in radians, within the hood's limits. */
    private double getLaunchAngle(double distance) {
        return ShotPhysics.launchAngle(
                distance,
                goalHeight - launchHeight,
                Math.toRadians(Math.max(flattestShot, launchAngleAtZeroHood + hoodMinAngle)),
                // Straight up or backwards can never reach the goal
                Math.toRadians(Math.min(88, launchAngleAtZeroHood + hoodMaxAngle))
        );
    }

    /** Hood angle in degrees for a distance in inches. */
    public double getHoodAngle(double distance) {

        if (distance <= 0 ||
                Double.isNaN(distance) ||
                Double.isInfinite(distance)) {
            return 0;
        }

        return Math.toDegrees(getLaunchAngle(distance)) - launchAngleAtZeroHood - hoodOffset;
    }

    private double hoodAngleToPosition(double degrees) {
        double angle = clamp(degrees, hoodMinAngle, hoodMaxAngle);
        return clamp(hoodZeroPosition + (angle - hoodMinAngle) / hoodDegreesPerPosition, 0, 1);
    }

    /** Seconds from the ball leaving the shooter to reaching the goal. */
    public double calculateFlightTime(double distance) {

        if (distance <= 0 ||
                Double.isNaN(distance) ||
                Double.isInfinite(distance)) {
            return 0;
        }

        double time = ShotPhysics.flightTime(
                distance, goalHeight - launchHeight, getLaunchAngle(distance))*1.1;

        return Double.isNaN(time) ? 0 : time;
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
        goalDistance = robot.getGoalDistance();
        if (!enabled) {
            targetSpeed = 0;
            motorOutput = 0;
            return;
        }

        if (manual) {
            setGoal(manualSpeed);
        } else if (Robot.shootingWhileMovingEnabled) {
            setGoal(ShootingWhileMoving.getFlywheelTicks());
            hoodAngle = ShootingWhileMoving.getHoodAngle();
        } else {
            speed = getFlywheelSpeed(goalDistance);
            hoodAngle = getHoodAngle(goalDistance);
            setGoal(speed);
        }

        double velocity = -robot.launchEncoder.getCorrectedVelocity();
        robot.telemetry.addData("Speed", velocity);
        robot.telemetry.addData("Target", targetSpeed);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Speed", velocity);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Target", targetSpeed);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Error", targetSpeed - velocity);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Power", -motorOutput);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Dist", goalDistance);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Hood Angle", hoodAngle);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("At Speed", isAtSpeed.getAsBoolean());
        PanelsTelemetry.INSTANCE.getTelemetry().update();
    }

    private void resetPid() {
        integralPower = 0;
        lastPidTime = 0;
    }

    private double calculatePid(double target, double velocity, double error) {
        long now = System.nanoTime();
        double derivative = 0;

        // Skip I and D on the first loop after bang-bang, when there is no previous sample
        if (lastPidTime != 0) {
            double dt = (now - lastPidTime) / 1e9;
            if (dt > 0) {
                integralPower = clamp(
                        integralPower + kI * error * dt,
                        -maxIntegralPower,
                        maxIntegralPower
                );
                // Uses measured velocity so target changes don't cause a kick
                derivative = -(velocity - lastVelocity) / dt;
            }
        }

        lastPidTime = now;
        lastVelocity = velocity;

        return clamp(
                kS + kV * target + kP * error + integralPower + kD * derivative,
                overspeedPower,
                maxPower
        );
    }

    @Override
    public void onNewExHubBulkData() {
        robot.hoodServo.set(hoodAngleToPosition(hoodAngle));
        double target = targetSpeed;
        double velocity = -robot.launchEncoder.getCorrectedVelocity();

        double error = target - velocity;

        if (!enabled || target <= 0) {
            resetPid();
            motorOutput = 0;
        } else if (Math.abs(error) > bangBangThreshold) {
            resetPid();
            motorOutput = error > 0 ? maxPower : overspeedPower;
        } else {
            motorOutput = calculatePid(target, velocity, error);
        }

        robot.launchMotor.set(-motorOutput);
    }
}
