package org.firstinspires.ftc.teamcode.Solvers.Subsystems;

import static org.firstinspires.ftc.teamcode.helpers.HelpersFunction.wrapAngleRadians;

import com.bylazar.configurables.annotations.Configurable;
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

@Configurable
public class ShootingWhileMoving extends SubsystemBase {

    private static final Robot robot = Robot.getInstance();
    private static final ShotParameters latestShot = new ShotParameters();

    // ===== Panels settings =====
    public static Mode mode = new Mode();
    public static Timing timing = new Timing();
    public static Weights weights = new Weights();
    public static Gains gains = new Gains();
    public static Filters filters = new Filters();

    public static class Mode {
        public boolean brakeBeforeShot = true; // true = robot stops before firing
    }

    public static class Timing {        // all in seconds
        public double shotLatency = 0.05; // fire command to ball exit
        public double powerDelay = 0.0;   // motor command to robot response
        public double turretLead = 0.07;  // turret lag while rotating
        public double brakeTime = 0.5;    // used by brakeBeforeShot
        public double tauForward = 0.4;   // forward acceleration time constant
        public double tauStrafe = 0.4;    // strafe acceleration time constant
    }

    public static class Weights {       // 0 = off, 1 = full
        public double velocity = 1.0;
        public double measuredAccel = 0.0;
        public double motorPower = 1.0;
        public double brake = 1.0;
    }

    public static class Gains {         // used when not braking before the shot
        public double radialIn = 4.5;   // driving toward goal
        public double radialOut = 4.8;  // driving away
        public double tangential = 5.5; // strafing around goal
        public double autoRadial = 5;
        public double autoTangential = 8;
    }

    public static class Filters {
        public double minSpeed = 4;         // in/s
        public double accelSmoothing = 0.3; // 0..1
        public double maxAccel = 300;       // in/s^2
        public double idlePower = 0.02;
        public int iterations = 5;          // flight time solver
    }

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

    /** Shooter offset from robot center (inches) */
    public static final double SHOOTER_OFFSET_X = 0.566141732283465;
    public static final double SHOOTER_OFFSET_Y = 0.0;

    public static void calculate(Pose robotPose, Vector2D robotVel, Vector2D accel,
                                 double angularVel, Pose goalPose, ShotParameters output) {
        double heading = robotPose.heading();
        double releaseHeading = heading + angularVel * timing.turretLead;
        Vector2D newOffset = Vector2D.cartesian(SHOOTER_OFFSET_X, SHOOTER_OFFSET_Y)
                .rotate(releaseHeading);

        double x = robotPose.x(), y = robotPose.y();
        double velX = robotVel.x(), velY = robotVel.y();
        double aX = accel.x(), aY = accel.y();

        // Fade motion in between half and full filters.minSpeed, so the aim doesn't jump
        double fade = Math.max(0, Math.min(1, 2 * robotVel.magnitude() / filters.minSpeed - 1));
        velX *= fade * weights.velocity;
        velY *= fade * weights.velocity;

        if (mode.brakeBeforeShot) {
            Pair<Vector2D, Vector2D> brake = AnisotropicLambertApproximator.project(
                    Vector2D.cartesian(velX, velY).rotate(-heading), timing.brakeTime);
            Vector2D disp = brake.first().rotate(heading);
            Vector2D endVel = brake.second().rotate(heading);
            // weights.brake blends between "keeps cruising" (0) and "brakes as modelled" (1)
            x += velX * timing.brakeTime + weights.brake * (disp.x() - velX * timing.brakeTime);
            y += velY * timing.brakeTime + weights.brake * (disp.y() - velY * timing.brakeTime);
            velX += weights.brake * (endVel.x() - velX);
            velY += weights.brake * (endVel.y() - velY);
            aX = 0;
            aY = 0;
        }

        // Predict motion until the ball leaves
        double nextX = velX + aX * timing.shotLatency;
        double nextY = velY + aY * timing.shotLatency;
        x += 0.5 * (velX + nextX) * timing.shotLatency + newOffset.x();
        y += 0.5 * (velY + nextY) * timing.shotLatency + newOffset.y();

        // The off-center launcher also moves when the robot spins
        velX = nextX - angularVel * newOffset.y();
        velY = nextY + angularVel * newOffset.x();

        // Split the velocity into toward-goal and sideways parts
        double angleToGoal = Math.atan2(goalPose.y() - y, goalPose.x() - x);
        double cos = Math.cos(angleToGoal), sin = Math.sin(angleToGoal);
        double vRad = velX * cos + velY * sin;
        double vTan = velY * cos - velX * sin;

        // Braking mode uses plain physics (gain 1), as TurretMath did
        double radGain = 1, tanGain = 1;
        if (!mode.brakeBeforeShot) {
            if (Robot.autoInitialied) {
                radGain = gains.autoRadial;
                tanGain = gains.autoTangential;
            } else {
                radGain = vRad >= 0 ? gains.radialIn : gains.radialOut;
                tanGain = gains.tangential;
            }
        }

        // Ball drift per second of flight, back in field coordinates
        double driftX = vRad * radGain * cos - vTan * tanGain * sin;
        double driftY = vRad * radGain * sin + vTan * tanGain * cos;

        // Solve for the flight time that matches the compensated distance
        double dx = goalPose.x() - x;
        double dy = goalPose.y() - y;
        double dist = Math.hypot(dx, dy);

        for (int i = 0; i < filters.iterations; i++) {
            double tof = robot.launcher.calculateFlightTime(dist);
            dx = goalPose.x() - (x + driftX * tof);
            dy = goalPose.y() - (y + driftY * tof);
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
            measuredX += filters.accelSmoothing * ((vel.x() - lastVel.x()) / dt - measuredX);
            measuredY += filters.accelSmoothing * ((vel.y() - lastVel.y()) / dt - measuredY);
        } else {
            measuredX = 0;
            measuredY = 0;
        }
        lastVel = vel;
        lastTime = now;
        return Vector2D.cartesian(measuredX, measuredY);
    }

    // Returns the motor command that was set timing.powerDelay seconds ago
    private double[] delayedPower(double now) {
        double pFL = fl.getPower(), pFR = fr.getPower();
        double pBL = bl.getPower(), pBR = br.getPower();
        boolean idle = Math.max(Math.max(Math.abs(pFL), Math.abs(pFR)),
                Math.max(Math.abs(pBL), Math.abs(pBR))) < filters.idlePower;

        powerHistory.addLast(new double[]{
                now,
                (pFL + pFR + pBL + pBR) / 4,
                (-pFL + pFR + pBL - pBR) / 4,
                idle ? 1 : 0
        });

        // Drop samples once a newer one is also old enough
        while (powerHistory.size() > 1) {
            double[] oldest = powerHistory.pollFirst();
            if (powerHistory.peekFirst()[0] > now - timing.powerDelay) {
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

        if (idle && vel.magnitude() < filters.minSpeed) {
            return Vector2D.cartesian(0, 0); // parked: ignore localizer noise
        }

        Vector2D body = vel.rotate(-heading);
        double modelX, modelY, weight;

        if (idle) {
            // Motors off: average braking acceleration over the latency window
            double dt = Math.max(timing.shotLatency, 0.01);
            Vector2D next = AnisotropicLambertApproximator.project(body, dt).second();
            modelX = (next.x() - body.x()) / dt;
            modelY = (next.y() - body.y()) / dt;
            weight = weights.brake;
        } else {
            modelX = (power[1] * Constants.foresightConfig.maxAchievableForwardVelocity.get()
                    - body.x()) / timing.tauForward;
            modelY = (power[2] * Constants.foresightConfig.maxAchievableStrafeVelocity.get()
                    - body.y()) / timing.tauStrafe;
            weight = weights.motorPower;
        }

        Vector2D model = Vector2D.cartesian(modelX, modelY).rotate(heading);
        double ax = weight * model.x() + weights.measuredAccel * measured.x();
        double ay = weight * model.y() + weights.measuredAccel * measured.y();

        double scale = Math.min(1, filters.maxAccel / Math.max(1e-9, Math.hypot(ax, ay)));
        return Vector2D.cartesian(ax * scale, ay * scale);
    }

    @Override
    public void onNewExHubBulkData() {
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