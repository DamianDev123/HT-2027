
package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import static org.firstinspires.ftc.teamcode.Solvers.Constants.ShootingWhileMovingConstants.*;
import static org.firstinspires.ftc.teamcode.helpers.HelpersFunction.wrapAngleRadians;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.utils.Pair;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.helpers.SubsystemBase;
import org.firstinspires.ftc.teamcode.Globals.Robot;
import org.firstinspires.ftc.teamcode.Solvers.Constants.LauncherConstants;
import org.firstinspires.ftc.teamcode.helpers.AnisotropicLambertApproximator;
import org.firstinspires.ftc.teamcode.helpers.HelpersFunction.ShotParameters;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayDeque;

public class ShootingWhileMoving extends SubsystemBase {

    private static final Robot robot = Robot.getInstance();
    private static final ShotParameters latestShot = new ShotParameters();
    private static final ShotParameters leadShot = new ShotParameters();
    private static volatile double flywheelTarget = 0;

    private final DcMotor fl, fr, bl, br;

    // {time, forward, left, idle}
    private final ArrayDeque<double[]> powerHistory = new ArrayDeque<>();

    private Vector2D lastVel;
    private double lastTime;
    private double measuredX, measuredY;
    private double slowModelX, slowModelY;
    private double brakeAmount;
    private boolean motorsIdle;
    private boolean holdingForBrake = false;
    private volatile boolean holdingFire = false;
    // When the current flywheel pause started, or 0 if not paused
    private double flywheelPauseStart = 0;

    public ShootingWhileMoving(HardwareMap h) {
        fl = h.get(DcMotor.class, "fl");
        fr = h.get(DcMotor.class, "fr");
        bl = h.get(DcMotor.class, "bl");
        br = h.get(DcMotor.class, "br");
    }

    public static void calculate(
            Pose robotPose,
            Vector2D robotVel,
            Vector2D accel,
            double angularVel,
            double brakeAmount,
            Pose goalPose,
            ShotParameters output
    ) {

        double heading = robotPose.heading();
        double releaseHeading = heading + angularVel * turretLead;

        // Shooter position relative to robot center
        Vector2D shooterOffset = Vector2D.cartesian(
                shooterOffsetX,
                shooterOffsetY
        ).rotate(releaseHeading);

        double velX = robotVel.x();
        double velY = robotVel.y();

        double aX = accel.x();
        double aY = accel.y();

        // Fade motion compensation near minimum speed
        double fade = Math.max(
                0,
                Math.min(1, 2 * robotVel.magnitude() / minSpeed - 1)
        );

        velX *= fade * velocityWeight;
        velY *= fade * velocityWeight;

        // Future robot position
        double predictedX = robotPose.x();
        double predictedY = robotPose.y();

        // -----------------------------------------
        // 1. BRAKING PREDICTION
        // -----------------------------------------

        // 0 = keeps driving, 1 = brakes to a stop before the shot
        double brake01 = brakeWeight * brakeAmount;

        if (brake01 > 0) {

            Vector2D bodyVelocity = Vector2D.cartesian(
                    velX,
                    velY
            ).rotate(-heading);

            Pair<Vector2D, Vector2D> brake =
                    AnisotropicLambertApproximator.project(
                            bodyVelocity,
                            brakeTime
                    );

            Vector2D brakeDisplacement =
                    brake.first().rotate(heading);

            Vector2D brakeVelocity =
                    brake.second().rotate(heading);

            // Blend between shooting now and shooting after braking
            predictedX += brake01 * brakeDisplacement.x();
            predictedY += brake01 * brakeDisplacement.y();

            velX += brake01 * (brakeVelocity.x() - velX);
            velY += brake01 * (brakeVelocity.y() - velY);

            // Braking model already includes the deceleration
            aX *= 1 - brake01;
            aY *= 1 - brake01;
        }

        // -----------------------------------------
        // 2. SHOT LATENCY PREDICTION
        // -----------------------------------------

        double nextX = velX + aX * shotLatency;
        double nextY = velY + aY * shotLatency;

        predictedX += 0.5 * (velX + nextX) * shotLatency;
        predictedY += 0.5 * (velY + nextY) * shotLatency;

        // -----------------------------------------
        // 3. SHOOTER OFFSET
        // -----------------------------------------

        predictedX += shooterOffset.x();
        predictedY += shooterOffset.y();

        // Velocity of the launcher, including rotational movement
        velX = nextX - angularVel * shooterOffset.y();
        velY = nextY + angularVel * shooterOffset.x();

        // -----------------------------------------
        // 4. RADIAL / TANGENTIAL VELOCITY
        // -----------------------------------------

        double angleToGoal = Math.atan2(
                goalPose.y() - predictedY,
                goalPose.x() - predictedX
        );

        double cos = Math.cos(angleToGoal);
        double sin = Math.sin(angleToGoal);

        double vRad = velX * cos + velY * sin;
        double vTan = velY * cos - velX * sin;

        // -----------------------------------------
        // 5. VELOCITY COMPENSATION
        // -----------------------------------------

        double radGain;
        double tanGain;

        if (Robot.autoInitialied) {
            radGain = autoRadialGain;
            tanGain = autoTangentialGain;
        } else {
            radGain = vRad >= 0 ? radialInGain : radialOutGain;
            tanGain = tangentialGain;
        }

        double driftX =
                vRad * radGain * cos
                        - vTan * tanGain * sin;

        double driftY =
                vRad * radGain * sin
                        + vTan * tanGain * cos;

        // -----------------------------------------
        // 6. BALL FLIGHT PREDICTION
        // -----------------------------------------

        double dx = goalPose.x() - predictedX;
        double dy = goalPose.y() - predictedY;

        double dist = Math.hypot(dx, dy);

        for (int i = 0; i < iterations; i++) {

            double tof = robot.launcher.calculateFlightTime(dist);

            dx = goalPose.x() - (predictedX + driftX * tof);
            dy = goalPose.y() - (predictedY + driftY * tof);

            dist = Math.hypot(dx, dy);
        }

        // -----------------------------------------
        // 7. SHOT PARAMETERS
        // -----------------------------------------

        double flywheelTicks = robot.launcher.getFlywheelSpeed(dist);
        double hoodAngle = robot.launcher.getHoodAngle(dist);

        double turretAngle = Math.toDegrees(
                wrapAngleRadians(
                        releaseHeading - Math.atan2(dy, dx)
                )
        );

        output.set(
                hoodAngle,
                turretAngle,
                flywheelTicks
        );

        // -----------------------------------------
        // 8. TELEMETRY
        // -----------------------------------------

        if (output != latestShot) return;

        robot.telemetry.addData("Current Pose", robotPose);

        robot.telemetry.addData(
                "Predicted Pose",
                new Pose(predictedX, predictedY, releaseHeading)
        );

        robot.telemetry.addData(
                "Pose Displacement",
                new Pose(
                        predictedX - robotPose.x(),
                        predictedY - robotPose.y()
                )
        );

        robot.telemetry.addData("Predicted Distance", dist);
        robot.telemetry.addData("Radial Velocity", vRad);
        robot.telemetry.addData("Tangential Velocity", vTan);
        robot.telemetry.addData("Flight Time", robot.launcher.calculateFlightTime(dist));
        robot.telemetry.addData("Turret Target", turretAngle);
    }

    private Vector2D measureAccel(Vector2D vel, double now) {

        double dt = now - lastTime;

        if (lastVel != null && dt > 0.001 && dt < 0.2) {

            measuredX += accelSmoothing *
                    ((vel.x() - lastVel.x()) / dt - measuredX);

            measuredY += accelSmoothing *
                    ((vel.y() - lastVel.y()) / dt - measuredY);

        } else {
            measuredX = 0;
            measuredY = 0;
            slowModelX = 0;
            slowModelY = 0;
        }

        lastVel = vel;
        lastTime = now;

        return Vector2D.cartesian(measuredX, measuredY);
    }

    // Returns the motor command that was set powerDelay seconds ago
    private double[] delayedPower(double now) {

        double pFL = fl.getPower();
        double pFR = fr.getPower();
        double pBL = bl.getPower();
        double pBR = br.getPower();

        boolean idle = Math.max(
                Math.max(Math.abs(pFL), Math.abs(pFR)),
                Math.max(Math.abs(pBL), Math.abs(pBR))
        ) < idlePower;

        powerHistory.addLast(new double[]{
                now,
                (pFL + pFR + pBL + pBR) / 4,
                (-pFL + pFR + pBL - pBR) / 4,
                idle ? 1 : 0
        });

        while (powerHistory.size() > 1) {

            double[] oldest = powerHistory.pollFirst();
            double[] next = powerHistory.peekFirst();

            if (next == null || next[0] > now - powerDelay) {
                powerHistory.addFirst(oldest);
                break;
            }
        }

        return powerHistory.peekFirst();
    }

    /**
     * Motor power shows a change in acceleration right away, but isn't exact. The measured
     * acceleration is right, but late. So use the measurement, plus whatever part of the
     * model's change the measurement hasn't caught up with yet.
     */
    public Vector2D estimateAccel(Vector2D vel, double heading) {

        double now = System.nanoTime() / 1e9;

        Vector2D measured = measureAccel(vel, now);

        double[] power = delayedPower(now);

        boolean idle = power[3] == 1;
        motorsIdle = idle;

        if (idle && vel.magnitude() < minSpeed) {
            slowModelX -= accelSmoothing * slowModelX;
            slowModelY -= accelSmoothing * slowModelY;
            return Vector2D.cartesian(0, 0);
        }

        Vector2D body = vel.rotate(-heading);

        double modelX;
        double modelY;
        double weight;

        if (idle) {

            double dt = Math.max(shotLatency, 0.01);

            Vector2D next =
                    AnisotropicLambertApproximator.project(
                            body,
                            dt
                    ).second();

            modelX = (next.x() - body.x()) / dt;
            modelY = (next.y() - body.y()) / dt;

            weight = brakeWeight;

        } else {

            modelX = (
                    power[1] *
                            Constants.foresightConfig.maxAchievableForwardVelocity.get()
                            - body.x()
            ) / tauForward;

            modelY = (
                    power[2] *
                            Constants.foresightConfig.maxAchievableStrafeVelocity.get()
                            - body.y()
            ) / tauStrafe;

            weight = motorPowerWeight;
        }

        Vector2D model = Vector2D.cartesian(
                modelX,
                modelY
        ).rotate(heading);

        // Same smoothing as the measurement, so the two cancel once it catches up
        slowModelX += accelSmoothing * (model.x() - slowModelX);
        slowModelY += accelSmoothing * (model.y() - slowModelY);

        double ax =
                weight * (model.x() - measuredAccelWeight * slowModelX)
                        + measuredAccelWeight * measured.x();

        double ay =
                weight * (model.y() - measuredAccelWeight * slowModelY)
                        + measuredAccelWeight * measured.y();

        double scale = Math.min(
                1,
                maxAccel / Math.max(1e-9, Math.hypot(ax, ay))
        );

        return Vector2D.cartesian(
                ax * scale,
                ay * scale
        );
    }

    /** How strongly the robot is braking, from 0 (driving) to 1 (stopping). */
    private static double senseBrake(Vector2D vel, Vector2D accel) {

        double speed = vel.magnitude();

        if (speed < 1e-6) {
            return 0;
        }

        // Acceleration against the direction of travel
        double decel = -(accel.x() * vel.x() + accel.y() * vel.y()) / speed;

        if (decel <= 0) {
            return 0;
        }

        double timeToStop = speed / decel;

        return Math.max(0, Math.min(1,
                (brakeNoneTimeToStop - timeToStop)
                        / Math.max(1e-6, brakeNoneTimeToStop - brakeFullTimeToStop)
        ));
    }

    @Override
    public void periodic() {

        Follower follower = robot.follower;

        Vector2D vel = follower.velocity().toVector2D();

        Vector2D accel = estimateAccel(
                vel,
                follower.pose().heading()
        );

        robot.telemetry.addData("Velocity", vel);
        robot.telemetry.addData("Acceleration", accel);

        double speed = vel.magnitude();

        if (!senseBraking) {
            brakeAmount = 0;
        } else if (!motorsIdle) {
            // The driver is driving again, so it won't stop. Reversing also slows the robot down,
            // but isn't braking. Clear this at once, since it cancels the acceleration
            brakeAmount = 0;
        } else if (speed >= minSpeed) {
            brakeAmount += brakeSmoothing * (senseBrake(vel, accel) - brakeAmount);
        }
        // Coasting below minSpeed the accel estimate reads 0, so keep the last value

        // The turret and flywheel can't track a hard stop, so aim at the stopping point and wait.
        // Once holding, it takes a clear release of the brake to resume, so feeding doesn't stutter.
        holdingForBrake = holdFireWhileBraking
                && Robot.shootingWhileMovingEnabled
                && speed > holdFireSpeed
                && brakeAmount > (holdingForBrake ? 0.3 : 0.5);

        // Balls that leave at speed need the real velocity, not the stopping point
        boolean firingAtSpeed = robot.storage.isShooting()
                && !holdingForBrake
                && speed > holdFireSpeed;

        double appliedBrake = firingAtSpeed ? 0 : brakeAmount;

        robot.telemetry.addData("Braking", appliedBrake);

        calculate(
                follower.pose(),
                vel,
                accel,
                follower.velocity().omega,
                appliedBrake,
                robot.getHive(),
                latestShot
        );

        // The flywheel is slow, so start changing speed before the robot does.
        // Taking the faster of the two keeps shots from falling short.
        double target = latestShot.flywheelTicks;

        if (!motorsIdle && flywheelLead > 0) {
            calculate(
                    follower.pose(),
                    Vector2D.cartesian(
                            vel.x() + accel.x() * flywheelLead,
                            vel.y() + accel.y() * flywheelLead
                    ),
                    Vector2D.cartesian(0, 0),
                    follower.velocity().omega,
                    appliedBrake,
                    robot.getHive(),
                    leadShot
            );
            target = Math.max(target, leadShot.flywheelTicks);
        }

        flywheelTarget = target;

        double flywheelError = -robot.launchEncoder.getCorrectedVelocity()
                - latestShot.flywheelTicks;

        boolean flywheelOff = waitForFlywheel
                && Robot.shootingWhileMovingEnabled
                && !LauncherConstants.manual
                && speed > holdFireSpeed
                && (flywheelError < -maxUnderspeed || flywheelError > maxOverspeed);

        if (!flywheelOff) flywheelPauseStart = 0;
        boolean holdingForFlywheel = flywheelOff && !flywheelWaitExpired();

        holdingFire = holdingForBrake || holdingForFlywheel;

        robot.telemetry.addData("Flywheel Error", flywheelError);
        robot.telemetry.addData("Holding Fire",
                holdingForBrake ? "braking" : holdingForFlywheel ? "flywheel" : "no");
    }

    /**
     * Each ball slows the flywheel, so while driving it may never fully catch up. After
     * maxFlywheelWait this lets balls through for flywheelFeedTime, then waits again.
     */
    private boolean flywheelWaitExpired() {
        double now = System.nanoTime() / 1e9;

        if (!robot.storage.isShooting()) {
            flywheelPauseStart = 0;
            return false;
        }
        if (flywheelPauseStart == 0
                || now - flywheelPauseStart > maxFlywheelWait + flywheelFeedTime) {
            flywheelPauseStart = now;
        }
        return now - flywheelPauseStart >= maxFlywheelWait;
    }

    /** True when a ball fed now would miss: mid hard stop, or flywheel off speed while moving. */
    public boolean isHoldingFire() {
        return holdingFire;
    }

    public static double getHoodAngle() {
        return latestShot.hoodAngle;
    }

    public static double getTurretAngle() {
        return latestShot.turretAngle;
    }

    public static double getFlywheelTicks() {
        return flywheelTarget;
    }
}
