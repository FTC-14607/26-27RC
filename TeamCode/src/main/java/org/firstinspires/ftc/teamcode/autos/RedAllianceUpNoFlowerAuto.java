package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED alliance, UP start, NO FLOWER pickups. Everything is in NoFlowerAutoBase.java. */
// RENAMED Dec 6: was "Red Up NO FLOWER". CLOSE = starts on the GARDEN end (right in front of its first shot);
// FAR = starts on the LOADING ZONE end. Class name unchanged so nothing else breaks.
@Autonomous(name = "Red CLOSE (Garden Side) - NO FLOWER", group = "Competition", preselectTeleOp = "Main TeleOp")
public class RedAllianceUpNoFlowerAuto extends NoFlowerAutoBase {
    @Override protected boolean isRed() { return true; }
    @Override protected Side side() { return Side.UP; }
}
