package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

public class Limelight {
    private final Limelight3A limelight;
    public static double Tx;
    public static double Ty;
    public static String Botpose;

    public Limelight(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
    }
    public void recordResults() {
        LLResult result = limelight.getLatestResult();
        if (result != null) {
            if (result.isValid()) {
                Pose3D botpose = result.getBotpose();
                Tx = result.getTx();
                Ty = result.getTy();
                Botpose = botpose.toString();
            }
        }
    }
    public void pipeline(int index) {
        limelight.pipelineSwitch(index);
    }
    public static double pullTx() {
        return Tx;
    }
    public static double pullTy() {
        return Ty;
    }
    public static String pullbotpose() {
        return Botpose;
    }
}
