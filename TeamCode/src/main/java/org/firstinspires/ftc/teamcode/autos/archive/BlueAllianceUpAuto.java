package org.firstinspires.ftc.teamcode.autos.archive;

// ARCHIVED Dec 6: flower autos are not used at this competition (we can't take from the FLOWERS), so this OpMode is
// @Disabled and hidden from the Driver Station. To bring it back: delete the @Disabled line below.
import org.firstinspires.ftc.teamcode.autos.AllianceAutoBase;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** NEW FILE (Dec 5 2026). BLUE, starting next to blue's UP cell (red Up rotated 180 deg: top wall, x 88). Everything is in AllianceAutoBase.java (one shared auto, mirrored for blue). */
@Disabled
@Autonomous(name = "Blue Alliance Up Auto", group = "Competition", preselectTeleOp = "Main TeleOp")
public class BlueAllianceUpAuto extends AllianceAutoBase {
    @Override protected boolean isRed() { return false; }
    @Override protected Side side() { return Side.UP; }
}
