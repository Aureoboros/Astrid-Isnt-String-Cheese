package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.TeleTourneyMechanismControls;

/** Same TeleTourney implementation and controls, with twice its default gate RPM. */
@TeleOp(name = "TeleTourneyDouble", group = "Competition")
public final class TeleTourneyDouble extends TeleTourney {
  @Override protected TeleTourneyMechanismControls createMechanismControls() {
    return new TeleTourneyMechanismControls(false, 2 * RobotConfig.TeleTourney.GATE_RPM);
  }
}
