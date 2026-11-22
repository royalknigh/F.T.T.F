package org.firstinspires.ftc.teamcode.configs;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.Telemetry;


public class LimelightController {

    private static boolean up;


    public static boolean checkTilt(Limelight3A limelight, boolean isBlue, Telemetry telemetry) {
        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {

            for (LLResultTypes.FiducialResult tag :
                    result.getFiducialResults()) {

                int id = tag.getFiducialId();

                telemetry.addData("Detected Tag ID", id);

                if (!isBlue) {

                    if (id == 30 || id == 31 || id == 32 || id == 33) {
                        up = false;
                        telemetry.addData("Tag: ", "RED DOWN");
                    }
                    else if (id == 34 || id == 35 || id == 36 || id == 37) {
                        up = true;
                        telemetry.addData("Tag: ", "RED UP");
                    }

                } else {

                    if (id == 38 || id == 39 || id == 40 || id == 41) {
                        up = false;
                        telemetry.addData("Tag: ", "BLUE DOWN");
                    }
                    else if (id == 42 || id == 43 || id == 44 || id == 45) {
                        up = true;
                        telemetry.addData("Tag: ", "BLUE UP");
                    }
                }
            }

        } else {
            telemetry.addData("Limelight", "No valid target");
        }
        telemetry.addData("BOOLEAN", up);   
        telemetry.update();

        return up;
    }
}