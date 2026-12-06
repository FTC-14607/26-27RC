package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE alliance, DOWN start, NO FLOWER pickups. Everything is in NoFlowerAutoBase.java. */
// RENAMED Dec 6: was "Blue Down NO FLOWER". CLOSE = starts on the GARDEN end (right in front of its first shot);
// FAR = starts on the LOADING ZONE end. Class name unchanged so nothing else breaks.
@Autonomous(name = "Blue FAR (Loading Zone Side) - NO FLOWER", group = "Competition", preselectTeleOp = "Main TeleOp")
public class BlueAllianceDownNoFlowerAuto extends NoFlowerAutoBase {
    @Override protected boolean isRed() { return false; }
    @Override protected Side side() { return Side.DOWN; }
}
