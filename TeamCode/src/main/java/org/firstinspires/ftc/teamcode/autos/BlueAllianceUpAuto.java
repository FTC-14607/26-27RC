package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** NEW FILE (Dec 5 2026, Claude). BLUE, starting next to blue's UP cell (red Up rotated 180 deg: top wall, x 88). Everything is in AllianceAutoBase.java (one shared auto, mirrored for blue). */
@Autonomous(name = "Blue Alliance Up Auto", group = "Competition", preselectTeleOp = "Main TeleOp")
public class BlueAllianceUpAuto extends AllianceAutoBase {
    @Override protected boolean isRed() { return false; }
    @Override protected Side side() { return Side.UP; }
}
