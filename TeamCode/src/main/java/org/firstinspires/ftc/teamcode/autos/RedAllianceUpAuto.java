package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED alliance, starting next to red's UP cell (bottom wall, x 56, facing the hive). Everything is in AllianceAutoBase.java (one shared auto, mirrored for blue). */
@Autonomous(name = "Red Alliance Up Auto", group = "Competition", preselectTeleOp = "Main TeleOp")
public class RedAllianceUpAuto extends AllianceAutoBase {
    @Override protected boolean isRed() { return true; }
    @Override protected Side side() { return Side.UP; }
}
