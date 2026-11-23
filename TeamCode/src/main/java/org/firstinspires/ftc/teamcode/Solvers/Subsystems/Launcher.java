
package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import dev.nextftc.control.ControlSystem;
import dev.nextftc.control.KineticState;
import dev.nextftc.control.feedback.PIDCoefficients;
import dev.nextftc.control.feedforward.BasicFeedforwardParameters;

import org.firstinspires.ftc.teamcode.Globals.Constants;
import org.firstinspires.ftc.teamcode.Globals.Robot;

import java.util.function.BooleanSupplier;

@Configurable
public class Launcher extends SubsystemBase {

    private final Robot robot = Robot.getInstance();

    // ==========================================
    // PID CONFIGURATION
    // ==========================================

    public static PIDCoefficients testPid =
            new PIDCoefficients(0.02, 0, 0);

    public static BasicFeedforwardParameters timeUnit =
            new BasicFeedforwardParameters(
                    0.00032, // kV
                    0.0,     // kA
                    0.09     // kS
            );

    public static ControlSystem spinner =
            ControlSystem.builder()
                    .velPid(testPid)
                    .basicFF(timeUnit)
                    .build();

    public static double maxPower = 1.0;

    public static double velocityTolerance = 10;

    // ==========================================
    // LAUNCHER SETTINGS
    // ==========================================

    public static double servoPos = 0.65;
    public static double speed = 1500;
    public static double goalDistance = 0;
    public static double manualSpeed = 1500;

    public static boolean manual = false;
    public static boolean enabled = true;

    public static double hoodMinimum = 0.0;

    // ==========================================
    // PROJECTILE PHYSICS
    // ==========================================

    public static double hiveHeight = 67.0;
    public static double hiveHeightT = 74.0;

    public static double shooterHeight = 6.0;

    public static double shootingAngle = 75.0;

    public static double gravity = 386.09;

    public static double exitVelocity = 0;
    public static double flightTime = 0;

    // ==========================================
    // CALIBRATION
    // ==========================================

    public static double calibrationSlope = 0.0;
    public static double calibrationIntercept = 0.0;

    // ==========================================
    // SHOOTING WHILE MOVING
    // ==========================================

    private boolean shotOnMove = false;
    public static double kpStatic = 0.025;
    public static double kpMoving = 0.025;

    private double shotSpeed = 0;
    private double shotAcceleration = 0;
    private double shotHood = 0.65;

    // ==========================================
    // PID STATE
    // ==========================================

    private double motorOutput = 0;
    private double targetSpeed = 0;

    // ==========================================
    // CONSTRUCTOR
    // ==========================================

    public Launcher() {
        spinner.setGoal(new KineticState(0, 0, 0));
    }

    // ==========================================
    // PROJECTILE EXIT VELOCITY
    // ==========================================
    public final BooleanSupplier isAtSpeed = () ->
            targetSpeed > 20 &&
                    Math.abs(
                            targetSpeed -
                                    -robot.launchEncoder.getCorrectedVelocity()
                    ) <= velocityTolerance;

    public double calculateExitVelocity(double distance) {

        double angle = Math.toRadians(shootingAngle);

        double deltaY = hiveHeight - shooterHeight;

        double denominator =
                2.0
                        * Math.pow(Math.cos(angle), 2)
                        * (distance * Math.tan(angle) - deltaY);

        if (distance <= 0 || denominator <= 0) {
            return 0;
        }

        double velocitySquared =
                (gravity * distance * distance) / denominator;

        if (velocitySquared <= 0 ||
                Double.isNaN(velocitySquared) ||
                Double.isInfinite(velocitySquared)) {
            return 0;
        }

        return Math.sqrt(velocitySquared);
    }

    // ==========================================
    // PROJECTILE FLIGHT TIME
    // ==========================================

    public double calculateFlightTime(double distance) {

        double heightDisplacement =
                hiveHeightT - shooterHeight;

        double angle = Math.toRadians(shootingAngle);

        double term =
                distance * Math.tan(angle) - heightDisplacement;

        double tSquared = (2.0 / gravity) * term;

        if (tSquared <= 0 ||
                Double.isNaN(tSquared) ||
                Double.isInfinite(tSquared)) {
            return 0;
        }

        return Math.sqrt(tSquared);
    }

    // ==========================================
    // MOTOR SPEED CONVERSION
    // ==========================================

    public double calculateMotorSpeed(double targetExitVelocity) {

        double angle = Math.toRadians(shootingAngle);

        double verticalVelocity =
                targetExitVelocity * Math.sin(angle);

        double discriminant =
                verticalVelocity * verticalVelocity
                        + 2.0 * gravity * shooterHeight;

        if (targetExitVelocity <= 0 ||
                discriminant < 0 ||
                Double.isNaN(discriminant) ||
                Double.isInfinite(discriminant)) {
            return 0;
        }

        double projectileFlightTime =
                (verticalVelocity + Math.sqrt(discriminant))
                        / gravity;

        double floorDistance =
                targetExitVelocity
                        * Math.cos(angle)
                        * projectileFlightTime;

        if (floorDistance <= 0 ||
                Double.isNaN(floorDistance) ||
                Double.isInfinite(floorDistance)) {
            return 0;
        }

        // Quadratic calibration:
        // distance = a*S^2 + b*S + c

        double a = 0.0000012987;
        double b = 0.0887706;
        double c = -59.1645;

        double quadraticDiscriminant =
                b * b - 4.0 * a * (c - floorDistance);

        if (quadraticDiscriminant < 0 ||
                Double.isNaN(quadraticDiscriminant) ||
                Double.isInfinite(quadraticDiscriminant)) {
            return 0;
        }

        double motorSpeed =
                (-b + Math.sqrt(quadraticDiscriminant))
                        / (2.0 * a);

        if (motorSpeed <= 0 ||
                Double.isNaN(motorSpeed) ||
                Double.isInfinite(motorSpeed)) {
            return 0;
        }

        robot.telemetry.addData(
                "Target Exit Velocity",
                targetExitVelocity
        );

        robot.telemetry.addData(
                "Equivalent Floor Distance",
                floorDistance
        );

        robot.telemetry.addData(
                "Calculated Motor Speed",
                motorSpeed
        );

        return Math.min(
                motorSpeed,
                Constants.LAUNCHER_MAX_VELOCITY
        );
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

        double clampedSpeed = Math.min(
                Math.abs(targetSpeed),
                Constants.LAUNCHER_MAX_VELOCITY
        );

        this.targetSpeed = clampedSpeed;

        // Preserve original negative velocity convention.
        spinner.setGoal(
                new KineticState(
                        0,
                        -clampedSpeed,
                        targetSpeed == 0 ? 0 : -targetAcceleration
                )
        );
    }

    // ==========================================
    // SHOOTING WHILE MOVING
    // ==========================================

    public void setShotOnMoveTarget(
            double targetSpeed,
            double targetAcceleration,
            double hoodPosition
    ) {

        shotOnMove = true;

        shotSpeed = targetSpeed;
        shotAcceleration = targetAcceleration;
        shotHood = hoodPosition;
    }

    public void clearShotOnMoveTarget() {

        shotOnMove = false;

        shotSpeed = 0;
        shotAcceleration = 0;
    }

    public boolean isShotOnMove() {
        return shotOnMove;
    }

    // ==========================================
    // ENABLE / DISABLE
    // ==========================================

    public void enable() {
        enabled = true;
    }

    public void stop() {

        enabled = false;

        shotOnMove = false;

        shotSpeed = 0;
        shotAcceleration = 0;

        targetSpeed = 0;

        motorOutput = 0;

        spinner.setGoal(new KineticState(0, 0, 0));

        robot.launchMotor.set(0);
    }

    // ==========================================
    // PID CONTROLLER
    // ==========================================

    public void update() {

        double currentVelocity =
                robot.launchEncoder.getCorrectedVelocity();

        // Zero target: stop motor.
        if (targetSpeed <= 0) {

            motorOutput = 0;

            spinner.setGoal(new KineticState(0, 0, 0));

            robot.launchMotor.set(0);

            return;
        }

        // Calculate PID output using measured velocity.
        motorOutput = spinner.calculate(
                new KineticState(
                        0,
                        currentVelocity,
                        0
                )
        );

        // Clamp motor power.
        motorOutput = Math.max(
                -maxPower,
                Math.min(motorOutput, maxPower)
        );

        robot.launchMotor.set(motorOutput);
    }

    // ==========================================
    // PERIODIC
    // ==========================================

    @Override
    public void periodic() {
        if(robot.follower.velocity().toVector().magnitude()<10){
            testPid.kP=kpStatic;
        }else {
            testPid.kP=kpMoving;
        }
        robot.telemetry.addData("Vel", robot.follower.velocity().toVector().magnitude());

        if (!enabled) {

            targetSpeed = 0;
            motorOutput = 0;

            spinner.setGoal(new KineticState(0, 0, 0));

            robot.launchMotor.set(0);

            return;
        }

        // ======================================
        // MANUAL MODE
        // ======================================

        if (manual) {

            setGoal(manualSpeed, 0);
        }

        // ======================================
        // SHOOTING WHILE MOVING
        // ======================================

        else if (shotOnMove) {

            setGoal(
                    shotSpeed,
                    shotAcceleration
            );

            servoPos = shotHood;
        }

        // ======================================
        // PHYSICS-BASED DISTANCE SHOOTING
        // ======================================

        else {

            goalDistance = robot.getGoalDistance();

            exitVelocity = calculateExitVelocity(goalDistance);

            flightTime = calculateFlightTime(goalDistance);

            speed = calculateMotorSpeed(exitVelocity);

            if (speed > 0) {
                setGoal(speed, 0);
            } else {
                setGoal(0, 0);
            }
        }

        // ======================================
        // HOOD CONTROL
        // ======================================

        servoPos = Math.max(
                servoPos,
                hoodMinimum
        );

        robot.hoodServo.set(servoPos);

        // ======================================
        // PID UPDATE
        // ======================================

        update();

        // ======================================
        // TELEMETRY
        // ======================================

        double currentVelocity =
                -robot.launchEncoder.getCorrectedVelocity();

        robot.telemetry.addData(
                "Launcher Target Velocity",
                -spinner.getGoal().getVelocity()
        );

        robot.telemetry.addData(
                "Launcher Current Velocity",
                currentVelocity
        );

        robot.telemetry.addData(
                "Launcher Error",
                targetSpeed - currentVelocity
        );

        robot.telemetry.addData(
                "Launcher Motor Output",
                motorOutput
        );

        robot.telemetry.addData(
                "Launcher Controller",
                "PID ONLY"
        );

        robot.telemetry.addData(
                "Launcher Target Acceleration",
                spinner.getGoal().getAcceleration()
        );

        robot.telemetry.addData(
                "Launcher Distance (in)",
                goalDistance
        );

        robot.telemetry.addData(
                "Required Exit Velocity (in/s)",
                exitVelocity
        );

        robot.telemetry.addData(
                "Projectile Flight Time (s)",
                flightTime
        );

        robot.telemetry.addData(
                "Calculated Motor Speed",
                speed
        );

        robot.telemetry.addData(
                "Launcher SOTM",
                shotOnMove
        );
    }
}
