package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED alliance, UP start, NO FLOWER pickups. Everything is in NoFlowerAutoBase.java. */
@Autonomous(name = "Red Up NO FLOWER", group = "Competition", preselectTeleOp = "Main TeleOp")
public class RedAllianceUpNoFlowerAuto extends NoFlowerAutoBase {
    @Override protected boolean isRed() { return true; }
    @Override protected Side side() { return Side.UP; }
}
