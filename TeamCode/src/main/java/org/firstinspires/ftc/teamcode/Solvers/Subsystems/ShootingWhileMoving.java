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
import org.firstinspires.ftc.teamcode.helpers.AnisotropicLambertApproximator;
import org.firstinspires.ftc.teamcode.helpers.HelpersFunction.ShotParameters;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayDeque;

public class ShootingWhileMoving extends SubsystemBase {

    private static final Robot robot = Robot.getInstance();
    private static final ShotParameters latestShot = new ShotParameters();

    private final DcMotor fl, fr, bl, br;

    // {time, forward, left, idle}
    private final ArrayDeque<double[]> powerHistory = new ArrayDeque<>();
    private Vector2D lastVel;
    private double lastTime, measuredX, measuredY;

    public ShootingWhileMoving(HardwareMap h) {
        fl = h.get(DcMotor.class, "fl");
        fr = h.get(DcMotor.class, "fr");
        bl = h.get(DcMotor.class, "bl");
        br = h.get(DcMotor.class, "br");
    }

    public static void calculate(Pose robotPose, Vector2D robotVel, Vector2D accel,
                                 double angularVel, Pose goalPose, ShotParameters output) {
        double heading = robotPose.heading();
        double releaseHeading = heading + angularVel * turretLead;
        boolean shouldBrakeBeforeShot = brakeBeforeShot;
        Vector2D newOffset = Vector2D.cartesian(shooterOffsetX, shooterOffsetY)
                .rotate(releaseHeading);

        double brakeDisplacementX;
        double brakeDisplacementY;
        double velX = robotVel.x(), velY = robotVel.y();
        double aX = accel.x(), aY = accel.y();

        // Fade motion in between half and full minSpeed, so the aim doesn't jump
        double fade = Math.max(0, Math.min(1, 2 * robotVel.magnitude() / minSpeed - 1));
        velX *= fade * velocityWeight;
        velY *= fade * velocityWeight;

        if (shouldBrakeBeforeShot) {
            Pair<Vector2D, Vector2D> brake = AnisotropicLambertApproximator.project(
                    Vector2D.cartesian(velX, velY).rotate(-heading), brakeTime);
            Vector2D disp = brake.first().rotate(heading);
            Vector2D endVel = brake.second().rotate(heading);
            // brakeWeight blends between "keeps cruising" (0) and "brakes as modelled" (1)
            brakeDisplacementX = velX * brakeTime
                    + brakeWeight * (disp.x() - velX * brakeTime);
            brakeDisplacementY = velY * brakeTime
                    + brakeWeight * (disp.y() - velY * brakeTime);
            velX += brakeWeight * (endVel.x() - velX);
            velY += brakeWeight * (endVel.y() - velY);
            aX = 0;
            aY = 0;
        } else {
            brakeDisplacementX = 0;
            brakeDisplacementY = 0;
        }

        // Predict motion until the ball leaves
        double nextX = velX + aX * shotLatency;
        double nextY = velY + aY * shotLatency;
        double predictedX = robotPose.x() + brakeDisplacementX
                + 0.5 * (velX + nextX) * shotLatency + newOffset.x();
        double predictedY = robotPose.y() + brakeDisplacementY
                + 0.5 * (velY + nextY) * shotLatency + newOffset.y();

        // The off-center launcher also moves when the robot spins
        velX = nextX - angularVel * newOffset.y();
        velY = nextY + angularVel * newOffset.x();

        // Split the velocity into toward-goal and sideways parts
        double angleToGoal = Math.atan2(
                goalPose.y() - predictedY,
                goalPose.x() - predictedX
        );
        double cos = Math.cos(angleToGoal), sin = Math.sin(angleToGoal);
        double vRad = velX * cos + velY * sin;
        double vTan = velY * cos - velX * sin;

        // Braking mode uses plain physics (gain 1), as TurretMath did
        double radGain = 1, tanGain = 1;
        if (!shouldBrakeBeforeShot) {
            if (Robot.autoInitialied) {
                radGain = autoRadialGain;
                tanGain = autoTangentialGain;
            } else {
                radGain = vRad >= 0 ? radialInGain : radialOutGain;
                tanGain = tangentialGain;
            }
        }

        // Ball drift per second of flight, back in field coordinates
        double driftX = vRad * radGain * cos - vTan * tanGain * sin;
        double driftY = vRad * radGain * sin + vTan * tanGain * cos;

        // Solve for the flight time that matches the compensated distance
        double dx = goalPose.x() - predictedX;
        double dy = goalPose.y() - predictedY;
        double dist = Math.hypot(dx, dy);

        for (int i = 0; i < iterations; i++) {
            double tof = robot.launcher.calculateFlightTime(dist);
            dx = goalPose.x() - (predictedX + driftX * tof);
            dy = goalPose.y() - (predictedY + driftY * tof);
            dist = Math.hypot(dx, dy);
        }

        double flywheelTicks = robot.launcher.getFlywheelSpeed(dist);
        double hoodAngle = robot.launcher.getHoodPos(dist);

        double turretAngle = wrapAngleRadians(
                Math.atan2(dy, dx) - releaseHeading);

        output.set(hoodAngle, turretAngle, flywheelTicks);
    }

    private Vector2D measureAccel(Vector2D vel, double now) {
        double dt = now - lastTime;
        if (lastVel != null && dt > 0.001 && dt < 0.2) {
            measuredX += accelSmoothing * ((vel.x() - lastVel.x()) / dt - measuredX);
            measuredY += accelSmoothing * ((vel.y() - lastVel.y()) / dt - measuredY);
        } else {
            measuredX = 0;
            measuredY = 0;
        }
        lastVel = vel;
        lastTime = now;
        return Vector2D.cartesian(measuredX, measuredY);
    }

    // Returns the motor command that was set powerDelay seconds ago
    private double[] delayedPower(double now) {
        double pFL = fl.getPower(), pFR = fr.getPower();
        double pBL = bl.getPower(), pBR = br.getPower();
        boolean idle = Math.max(Math.max(Math.abs(pFL), Math.abs(pFR)),
                Math.max(Math.abs(pBL), Math.abs(pBR))) < idlePower;

        powerHistory.addLast(new double[]{
                now,
                (pFL + pFR + pBL + pBR) / 4,
                (-pFL + pFR + pBL - pBR) / 4,
                idle ? 1 : 0
        });

        // Drop samples once a newer one is also old enough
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

    private Vector2D estimateAccel(Vector2D vel, double heading) {
        double now = System.nanoTime() / 1e9;
        Vector2D measured = measureAccel(vel, now);
        double[] power = delayedPower(now);
        boolean idle = power[3] == 1;

        if (idle && vel.magnitude() < minSpeed) {
            return Vector2D.cartesian(0, 0); // parked: ignore localizer noise
        }

        Vector2D body = vel.rotate(-heading);
        double modelX, modelY, weight;

        if (idle) {
            // Motors off: average braking acceleration over the latency window
            double dt = Math.max(shotLatency, 0.01);
            Vector2D next = AnisotropicLambertApproximator.project(body, dt).second();
            modelX = (next.x() - body.x()) / dt;
            modelY = (next.y() - body.y()) / dt;
            weight = brakeWeight;
        } else {
            modelX = (power[1] * Constants.foresightConfig.maxAchievableForwardVelocity.get()
                    - body.x()) / tauForward;
            modelY = (power[2] * Constants.foresightConfig.maxAchievableStrafeVelocity.get()
                    - body.y()) / tauStrafe;
            weight = motorPowerWeight;
        }

        Vector2D model = Vector2D.cartesian(modelX, modelY).rotate(heading);
        double ax = weight * model.x() + measuredAccelWeight * measured.x();
        double ay = weight * model.y() + measuredAccelWeight * measured.y();

        double scale = Math.min(1, maxAccel / Math.max(1e-9, Math.hypot(ax, ay)));
        return Vector2D.cartesian(ax * scale, ay * scale);
    }

    @Override
    public void periodic() {
        Follower follower = robot.follower;
        Vector2D vel = follower.velocity().toVector2D();

        Vector2D accel = estimateAccel(vel, follower.pose().heading());

        calculate(
                follower.pose(),
                vel,
                accel,
                follower.velocity().omega,
                robot.getHive(),
                latestShot
        );
    }

    public static double getHoodAngle() {
        return latestShot.hoodAngle;
    }

    public static double getTurretAngle() {
        return latestShot.turretAngle;
    }

    public static double getFlywheelTicks() {
        return latestShot.flywheelTicks;
    }
}