package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import static org.firstinspires.ftc.teamcode.Solvers.Constants.LauncherConstants.*;

import com.bylazar.telemetry.PanelsTelemetry;

import org.firstinspires.ftc.teamcode.Globals.Robot;
import org.firstinspires.ftc.teamcode.helpers.SubsystemBase;

import java.util.function.BooleanSupplier;

public class Launcher extends SubsystemBase {
    private static final double[] DISTANCES = {
            23.0, 31.0, 43.0, 46.0, 51.0, 59.0, 64.0, 75.0, 89.0
    };
    private static final double[] WHEEL_SPEEDS = {
            1650.0, 1660.0, 1700.0, 1720.0, 1800.0, 1870.0, 1900.0, 1920.0, 1980.0
    };
    private static final double[] HOOD_POSITIONS = {
            0.69, 0.72, 0.74, 0.755, 0.785, 0.795, 0.805, 0.815, 0.825
    };

    private final Robot robot = Robot.getInstance();

    private volatile double targetSpeed;
    private volatile double motorOutput;
    private volatile boolean stopped;
    private volatile double hoodPos = 0.7;
    private volatile double goalDistance;
    private volatile double speed;

    public final BooleanSupplier isAtSpeed = () ->
            enabled
                    && targetSpeed > 20
                    && Math.abs(targetSpeed + robot.launchEncoder.getVelocity()) <= velocityTolerance;

    public void resetForOpMode() {
        stopped = false;
        targetSpeed = 0;
        motorOutput = 0;
        hoodPos = 0.7;
        goalDistance = 0;
        speed = 0;
    }

    public void stop() {
        stopped = true;
        targetSpeed = 0;
        motorOutput = 0;
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(value, max));
    }

    private double interpolate(double distance, double[] values) {
        if (distance <= DISTANCES[0]) {
            return values[0];
        }
        int last = DISTANCES.length - 1;
        if (distance >= DISTANCES[last]) {
            return values[last];
        }

        for (int i = 1; i < DISTANCES.length; i++) {
            if (distance <= DISTANCES[i]) {
                double fraction = (distance - DISTANCES[i - 1])
                        / (DISTANCES[i] - DISTANCES[i - 1]);
                return values[i - 1] + fraction * (values[i] - values[i - 1]);
            }
        }
        return values[last];
    }

    public double getFlywheelSpeed(double distance) {
        if (distance <= 0 || Double.isNaN(distance) || Double.isInfinite(distance)) {
            return 0;
        }
        return Math.min(interpolate(distance, WHEEL_SPEEDS) + offsetR, LAUNCHER_MAX_VELOCITY);
    }

    public double getHoodPos(double distance) {
        if (Double.isNaN(distance) || Double.isInfinite(distance)) {
            return 0.7;
        }
        return interpolate(distance, HOOD_POSITIONS) - hoodOffset;
    }

    public double calculateFlightTime(double distance) {
        double heightDisplacement = hiveHeightT - shooterHeight;
        double angle = Math.toRadians(shootingAngle);
        double term = distance * Math.tan(angle) - heightDisplacement;
        double tSquared = (2.0 / gravity) * term;

        if (tSquared <= 0 || Double.isNaN(tSquared) || Double.isInfinite(tSquared)) {
            return 0;
        }
        return Math.sqrt(tSquared);
    }

    public void setGoal(double targetSpeed) {
        this.targetSpeed = Math.max(
                LAUNCHER_MIN_VELOCITY,
                Math.min(Math.abs(targetSpeed), LAUNCHER_MAX_VELOCITY)
        );
    }

    @Override
    public void periodic() {
        if (stopped || !enabled) {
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

        double velocity = -robot.launchEncoder.getVelocity();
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
        robot.hoodServo.setPosition(clamp(hoodPos, hoodMinPosition, hoodMaxPosition));

        double target = targetSpeed;
        double velocity = -robot.launchEncoder.getVelocity();

        if (!enabled || target <= 0) {
            motorOutput = 0;
        } else if (velocity < target) {
            motorOutput = maxPower;
        } else {
            motorOutput = kV * target * 0.5;
        }

        double power = -motorOutput;
        robot.launchMotor.setPower(power);
        robot.launchMotor2.setPower(power);
    }
}
