package org.firstinspires.ftc.teamcode.autos.archive;

// ARCHIVED Dec 6: flower autos are not used at this competition (we can't take from the FLOWERS), so this OpMode is
// @Disabled and hidden from the Driver Station. To bring it back: delete the @Disabled line below.
import org.firstinspires.ftc.teamcode.autos.AllianceAutoBase;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** NEW FILE (Dec 5 2026). RED, starting on the top wall (x 61) next to our DOWN cell. Everything is in AllianceAutoBase.java (one shared auto, mirrored for blue). */
@Disabled
@Autonomous(name = "Red Alliance Down Auto", group = "Competition", preselectTeleOp = "Main TeleOp")
public class RedAllianceDownAuto extends AllianceAutoBase {
    @Override protected boolean isRed() { return true; }
    @Override protected Side side() { return Side.DOWN; }
}
