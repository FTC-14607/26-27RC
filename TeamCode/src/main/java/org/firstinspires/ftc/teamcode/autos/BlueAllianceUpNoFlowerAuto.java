package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE alliance, UP start, NO FLOWER pickups. Everything is in NoFlowerAutoBase.java. */
@Autonomous(name = "Blue Up NO FLOWER", group = "Competition", preselectTeleOp = "Main TeleOp")
public class BlueAllianceUpNoFlowerAuto extends NoFlowerAutoBase {
    @Override protected boolean isRed() { return false; }
    @Override protected Side side() { return Side.UP; }
}
