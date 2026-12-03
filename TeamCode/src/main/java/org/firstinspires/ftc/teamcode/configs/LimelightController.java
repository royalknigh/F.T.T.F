package org.firstinspires.ftc.teamcode.configs;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.Telemetry;


public class LimelightController {

    private static boolean up;



    public static boolean checkTilt(
            Limelight3A limelight,
            boolean isBlue,
            Telemetry telemetry) {

        up = false;

        LLResult result = limelight.getLatestResult();

//        telemetry.addData("LL Result Null", result == null);

        if (result != null) {
//            telemetry.addData("LL Valid", result.isValid());
//
//            telemetry.addData(
//                    "Fiducial Count",
//                    result.getFiducialResults().size()
//            );

            for (LLResultTypes.FiducialResult tag :
                    result.getFiducialResults()) {

                int id = tag.getFiducialId();

//                telemetry.addData("Detected ID", id);

                if (!isBlue && id >= 30 && id <= 37) {
                    up = true;
                }

                if (isBlue && id >= 38 && id <= 45) {
                    up = true;
                }
            }
        }

//        telemetry.addData("Controller UP", up);
//        telemetry.update();

        return up;
    }
}