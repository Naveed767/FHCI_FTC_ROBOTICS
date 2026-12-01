package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * RED AUTO
 *   Place the robot: back against the AUDIENCE wall (closest to the audience), on the RED half,
 *   robot center 13 in from the center line, shooter facing the HIVE.
 *   All the real code is in BioBuzzAutoBase.java.
 *
 *   Same moves as blue on purpose: the field is rotated 180 degrees between alliances.
 */
@Autonomous(name = "BIOBUZZ Red Auto", group = "BIOBUZZ")
public class RedAuto extends BioBuzzAutoBase {
    @Override
    protected boolean isRed() {
        return true;    // looks for red tags 34-37 (start side) and 30-33 (other side)
    }
}
