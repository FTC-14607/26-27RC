package org.firstinspires.ftc.teamcode.autos.archive;

// ARCHIVED Dec 6: flower autos are not used at this competition (we can't take from the FLOWERS), so this OpMode is
// @Disabled and hidden from the Driver Station. To bring it back: delete the @Disabled line below.
import org.firstinspires.ftc.teamcode.autos.AllianceAutoBase;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED alliance, starting next to red's UP cell (bottom wall, x 56, facing the hive). Everything is in AllianceAutoBase.java (one shared auto, mirrored for blue). */
@Disabled
@Autonomous(name = "Red Alliance Up Auto", group = "Competition", preselectTeleOp = "Main TeleOp")
public class RedAllianceUpAuto extends AllianceAutoBase {
    @Override protected boolean isRed() { return true; }
    @Override protected Side side() { return Side.UP; }
}
