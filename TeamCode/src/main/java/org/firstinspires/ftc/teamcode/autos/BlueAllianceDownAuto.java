package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** NEW FILE (Dec 5 2026, Claude). BLUE, starting next to blue's DOWN cell (red Down rotated 180 deg: bottom wall, x 83). Everything is in AllianceAutoBase.java (one shared auto, mirrored for blue). */
@Autonomous(name = "Blue Alliance Down Auto", group = "Competition", preselectTeleOp = "Main TeleOp")
public class BlueAllianceDownAuto extends AllianceAutoBase {
    @Override protected boolean isRed() { return false; }
    @Override protected Side side() { return Side.DOWN; }
}
