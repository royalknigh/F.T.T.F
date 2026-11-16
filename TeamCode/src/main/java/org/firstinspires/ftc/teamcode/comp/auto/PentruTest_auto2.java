//package org.firstinspires.ftc.teamcode.comp.auto;
//
//import com.pedropathing.follower.Follower;
//import com.pedropathing.geometry.BezierCurve;
//import com.pedropathing.geometry.BezierLine;
//import com.pedropathing.geometry.Pose;
//import com.pedropathing.paths.PathChain;
//import com.pedropathing.util.Timer;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import org.firstinspires.ftc.teamcode.comp.tele.Tele;
//import org.firstinspires.ftc.teamcode.configs.Configuration;
//import org.firstinspires.ftc.teamcode.configs.LaunchSystem;
//import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
//
//@Autonomous(name = "Test Auto")
//public class PentruTest_auto2 extends LinearOpMode {
//    DcMotor leftFrontDrive;
//    DcMotor leftBackDrive;
//    DcMotor rightFrontDrive;
//    DcMotor rightBackDrive;
//    DcMotor im;
//
//    @Override
//    public void runOpMode() {
//        leftFrontDrive = hardwareMap.get(DcMotor.class, "fl");
//        leftBackDrive = hardwareMap.get(DcMotor.class, "bl");
//        rightFrontDrive = hardwareMap.get(DcMotor.class, "fr");
//        rightBackDrive = hardwareMap.get(DcMotor.class, "br");
//        ElapsedTime timer = new ElapsedTime();
//
//        // Put initialization blocks here
//        waitForStart();
//        // Put run blocks here
//
//
//
//        timer.reset();
//        while (opModeIsActive()) {
//            // Put loop blocks here
//            if(timer.seconds()<2){
//                leftFrontDrive.setPower(-0.4);
//                leftBackDrive.setPower(-0.4);
//                rightFrontDrive.setPower(0.4);
//                rightBackDrive.setPower(0.4); }
//            if(timer.seconds()>2 && timer.seconds()<6){
//                leftFrontDrive.setPower(0.5);
//                leftBackDrive.setPower(0.5);
//                rightFrontDrive.setPower(0.5);
//                rightBackDrive.setPower(0.5);
//            }
//
//            if(timer.seconds()>6 && timer.seconds()<10){
//                leftFrontDrive.setPower(-0.5);
//                leftBackDrive.setPower(-0.5);
//                rightFrontDrive.setPower(-0.5);
//                rightBackDrive.setPower(-0.5);
//            }
//
//            if(timer.seconds()>10 && timer.seconds()<12){
//                leftFrontDrive.setPower(0.4);
//                leftBackDrive.setPower(0.4);
//                rightFrontDrive.setPower(-0.4);
//                rightBackDrive.setPower(-0.4);
//            }
//
//            if(timer.seconds()>12 && timer.seconds()<16){
//                leftFrontDrive.setPower(-1);
//                leftBackDrive.setPower(-1);
//                rightFrontDrive.setPower(-1);
//                rightBackDrive.setPower(-1);
//            }
//
//            if(timer.seconds()>16 && timer.seconds()<20){
//                leftFrontDrive.setPower(1);
//                leftBackDrive.setPower(1);
//                rightFrontDrive.setPower(1);
//                rightBackDrive.setPower(1);
//            }
//
//            if(timer.seconds()>20){
//                leftFrontDrive.setPower(0);
//                leftBackDrive.setPower(0);
//                rightFrontDrive.setPower(0);
//                rightBackDrive.setPower(0);
//            }
//            //if(timer.seconds()>20)
//            //    robot.Bubuie();
//
//        }
//    }
//
//
//}