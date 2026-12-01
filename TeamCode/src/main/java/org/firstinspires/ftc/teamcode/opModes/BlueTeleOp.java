package org.firstinspires.ftc.teamcode.opModes;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.resources.FieldSideTargetSelector;
import org.firstinspires.ftc.teamcode.resources.FieldTarget;

@TeleOp(name = "BIOBUZZ Blue", group = "BIOBUZZ")
public class BlueTeleOp extends Test {
    // Selected blue CELL points from the team's visualizer. Not a live CELL-state estimate.
    // Pivot offset is the team's approximate measurement: 4 in forward, centered laterally.
    private static final FieldTarget BLUE_LOW_Y_CELL = new FieldTarget(
            "BLUE lower-Y CELL (84.18, 58.87)", 84.18, 58.87, 4.0, 0.0);
    private static final FieldTarget BLUE_HIGH_Y_CELL = new FieldTarget(
            "BLUE higher-Y CELL (84.18, 85.21)", 84.18, 85.21, 4.0, 0.0);
    // The screenshot's (22.34, 71.03) is a point ON the horizontal split line,
    // not a CELL target. Robot center Y selects an approach within the BLUE alliance.
    public static final double CELL_SPLIT_Y_IN = 71.03;
    public static final double CELL_SWITCH_HYSTERESIS_IN = 2.0;
    private final FieldSideTargetSelector cellSelector = new FieldSideTargetSelector(
            BLUE_LOW_Y_CELL, BLUE_HIGH_Y_CELL, CELL_SPLIT_Y_IN, CELL_SWITCH_HYSTERESIS_IN);
    @Override
    protected Alliance getAlliance() {
        return Alliance.BLUE;
    }
    @Override
    protected Pose getFieldStartPose() {
        return PoseFactory.degrees().of(133.4, 62.2, 180);
    }

    @Override
    protected FieldTarget getPreAimTarget() {
        return cellSelector.getSelectedTarget();
    }

    @Override
    protected void updatePreAimTarget(Pose pose, boolean reset) {
        if (reset) cellSelector.reset(pose.y());
        else cellSelector.select(pose.y());
    }

    @Override
    protected String getPreAimSelectionRule() {
        return "POSE SIDE ONLY: switch LOW at Y <= 69.03; HIGH at Y >= 73.03 in";
    }
}
