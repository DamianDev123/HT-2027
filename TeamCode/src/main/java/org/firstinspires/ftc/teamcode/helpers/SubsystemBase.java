/*----------------------------------------------------------------------------*/
/* Copyright (c) 2018-2019 FIRST. All Rights Reserved.                        */
/* Open Source Software - may be modified and shared by FRC teams. The code   */
/* must be accompanied by the FIRST BSD license file in the root directory of */
/* the project.                                                               */
/*----------------------------------------------------------------------------*/

package org.firstinspires.ftc.teamcode.helpers;

import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.Subsystem;

/**
 * A base for subsystems and provides a more intuitive
 * method for setting the default command.
 *
 * @author Jackson
 */
public abstract class SubsystemBase implements Subsystem {

    protected String m_name = this.getClass().getSimpleName();

    public SubsystemBase() {
        CommandScheduler.getInstance().registerSubsystem(this);
    }

    public String getName() {
        return m_name;
    }

    public void setName(String name) {
        m_name = name;
    }

    public String getSubsystem() {
        return getName();
    }

    public void setSubsystem(String subsystem) {
        setName(subsystem);
    }
    /// When new data is available from the control hub. This only runs if blaze
    /// is enabled. Subsystems should make sure that they function without blaze
    public void onNewCtrlHubBulkData() {}

    /// When new pinpoint data is available. This only runs if blaze is enabled.
    /// Subsystems should make sure that they function without blaze.
    public void onNewPinpointData() {}
}
