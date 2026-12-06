package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED alliance, DOWN start, NO FLOWER pickups. Everything is in NoFlowerAutoBase.java. */
@Autonomous(name = "Red Down NO FLOWER", group = "Competition", preselectTeleOp = "Main TeleOp")
public class RedAllianceDownNoFlowerAuto extends NoFlowerAutoBase {
    @Override protected boolean isRed() { return true; }
    @Override protected Side side() { return Side.DOWN; }
}
