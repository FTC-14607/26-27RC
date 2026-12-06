package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE alliance, DOWN start, NO FLOWER pickups. Everything is in NoFlowerAutoBase.java. */
@Autonomous(name = "Blue Down NO FLOWER", group = "Competition", preselectTeleOp = "Main TeleOp")
public class BlueAllianceDownNoFlowerAuto extends NoFlowerAutoBase {
    @Override protected boolean isRed() { return false; }
    @Override protected Side side() { return Side.DOWN; }
}
