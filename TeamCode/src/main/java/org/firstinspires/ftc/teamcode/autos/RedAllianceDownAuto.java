package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** NEW FILE (Dec 5 2026, Claude). RED, starting on the top wall (x 61) next to our DOWN cell. Everything is in AllianceAutoBase.java (one shared auto, mirrored for blue). */
@Autonomous(name = "Red Alliance Down Auto", group = "Competition", preselectTeleOp = "Main TeleOp")
public class RedAllianceDownAuto extends AllianceAutoBase {
    @Override protected boolean isRed() { return true; }
    @Override protected Side side() { return Side.DOWN; }
}
