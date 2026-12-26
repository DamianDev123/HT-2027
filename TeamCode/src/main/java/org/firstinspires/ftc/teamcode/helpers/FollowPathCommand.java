package org.firstinspires.ftc.teamcode.helpers;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Globals.Robot;

import java.util.Collections;
import java.util.Map;
import java.util.WeakHashMap;

public class FollowPathCommand {
    private static final Map<Follower, Double> globalMaxPowers =
            Collections.synchronizedMap(new WeakHashMap<>());

    private final Follower follower;
    private final Path path;
    private final boolean holdEnd;
    private double maxPower = Double.NaN;
    private double globalMaxPower = Double.NaN;

    public FollowPathCommand(Follower follower, Path path) {
        this(follower, path, true);
    }

    public FollowPathCommand(Follower follower, Path path, boolean holdEnd) {
        this.follower = follower;
        this.path = path;
        this.holdEnd = holdEnd;
    }

    public FollowPathCommand(Follower follower, Path path, double maxPower) {
        this(follower, path, true, maxPower);
    }

    public FollowPathCommand(Follower follower, Path path, boolean holdEnd, double maxPower) {
        this(follower, path, holdEnd);
        this.maxPower = validateMaxPower(maxPower, "maxPower");
    }

    /**
     * Sets the maximum power for this path and future paths for this follower
     * that do not provide their own limit. Pass 1.0 to clear the limit.
     */
    public FollowPathCommand setGlobalMaxPower(double globalMaxPower) {
        this.globalMaxPower = validateMaxPower(globalMaxPower, "globalMaxPower");
        this.maxPower = this.globalMaxPower;
        return this;
    }

    public Command command() {
        boolean[] previousHoldEnd = new boolean[1];

        return Command.build()
                .setStart(() -> {
                    if (!Double.isNaN(globalMaxPower)) {
                        globalMaxPowers.put(follower, globalMaxPower);
                    }

                    double pathMaxPower = maxPower;
                    if (Double.isNaN(pathMaxPower)) {
                        Double remembered = globalMaxPowers.get(follower);
                        if (remembered != null) {
                            pathMaxPower = remembered;
                        }
                    }

                    Path pathToFollow = path;
                    if (!Double.isNaN(pathMaxPower)) {
                        pathToFollow = path.with(foresightConfig().maxPathSpeed.at(pathMaxPower));
                    }

                    previousHoldEnd[0] = follower.holdEnd.get();
                    follower.holdEnd.set(holdEnd);
                    follower.follow(pathToFollow);
                })
                .setDone(follower::atParametricEnd)
                .setEnd(endCondition -> {
                    if (endCondition == EndCondition.INTERRUPTED && follower.following()) {
                        if (holdEnd) {
                            follower.hold(follower.pose());
                        } else {
                            follower.stop();
                        }
                    }
                    follower.holdEnd.set(previousHoldEnd[0]);
                })
                .requiring(Robot.getInstance().drivetrain);
    }

    public Command withTimeout(double timeoutMs) {
        return command().raceWith(Commands.waitMs(timeoutMs));
    }

    private double validateMaxPower(double value, String name) {
        if (Double.isNaN(value) || value <= 0 || value > 1) {
            throw new IllegalArgumentException(name + " must be in (0, 1], but was " + value);
        }
        foresightConfig();
        return value;
    }

    private ForesightConfig foresightConfig() {
        Algorithm algorithm = follower.algorithm();
        if (!(algorithm instanceof Foresight)) {
            throw new UnsupportedOperationException(
                    "FollowPathCommand maxPower requires Pedro Pathing's Foresight algorithm; got "
                            + algorithm + ". Limit speed in the algorithm config instead."
            );
        }
        return ((Foresight) algorithm).config;
    }
}
