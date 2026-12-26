package org.firstinspires.ftc.teamcode.helpers;

import dev.nextftc.robot.Mechanism;

/**
 * Shared mechanism base with hooks for high-rate Blaze data callbacks.
 */
public abstract class SubsystemBase implements Mechanism {
    private String name = getClass().getSimpleName();

    public String getName() {
        return name;
    }

    public void setName(String name) {
        this.name = name;
    }

    public String getSubsystem() {
        return getName();
    }

    public void setSubsystem(String subsystem) {
        setName(subsystem);
    }

    /**
     * Called when Blaze has fresh Expansion Hub bulk data.
     * Keep work here limited to control calculations and hardware writes.
     */
    public void onNewExHubBulkData() {}

    /**
     * Called when Blaze has fresh Pinpoint localization data.
     */
    public void onNewPinpointData() {}
}
