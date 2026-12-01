package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * BLUE AUTO
 *   Place the robot: back against the REAR wall (far from the audience), on the BLUE half,
 *   robot center 13 in from the center line, shooter facing the HIVE.
 *   All the real code is in BioBuzzAutoBase.java.
 */
@Autonomous(name = "BIOBUZZ Blue Auto", group = "BIOBUZZ")
public class BlueAuto extends BioBuzzAutoBase {
    @Override
    protected boolean isRed() {
        return false;   // looks for blue tags 42-45 (start side) and 38-41 (other side)
    }
}
