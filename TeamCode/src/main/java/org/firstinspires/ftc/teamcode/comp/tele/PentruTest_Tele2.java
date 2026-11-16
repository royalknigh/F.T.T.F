//package org.firstinspires.ftc.teamcode.comp.tele;
//
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//@TeleOp(name="Test Tele")
//public class PentruTest_Tele2 extends LinearOpMode {
//
//    // Declare OpMode members for each of the 4 motors.
//    private ElapsedTime runtime = new ElapsedTime();
//    private DcMotor lf = null;
//    private DcMotor lb = null;
//    private DcMotor rf = null;
//    private DcMotor rb = null;
//    private DcMotor im = null;
//    private DcMotor launchMotor1 = null;
//    private DcMotor launchMotor2 = null;
//    private DcMotor turretMotor = null;
//
//
//
//    @Override
//    public void runOpMode() {
//
//        // Initialize the hardware variables. Note that the strings used here must correspond
//        // to the names assigned during the robot configuration step on the DS or RC devices.
//        lf  = hardwareMap.get(DcMotor.class, "fl");
//        lb  = hardwareMap.get(DcMotor.class, "bl");
//        rf = hardwareMap.get(DcMotor.class, "fr");
//        rb = hardwareMap.get(DcMotor.class, "br");
//        im = hardwareMap.get(DcMotor.class, "im");
//        launchMotor1 = (DcMotorEx) hardwareMap.get(DcMotor.class, "lm1");
//        launchMotor2 = (DcMotorEx) hardwareMap.get(DcMotor.class, "lm2");
//        turretMotor = (DcMotorEx) hardwareMap.get(DcMotor.class, "encoder");
//
//        lf.setDirection(DcMotor.Direction.REVERSE);
//        lb.setDirection(DcMotor.Direction.REVERSE);
//        rf.setDirection(DcMotor.Direction.FORWARD);
//        rb.setDirection(DcMotor.Direction.FORWARD);
//
//        // Wait for the game to start (driver presses START)
//        telemetry.addData("Status", "Initialized");
//        telemetry.update();
//
//        waitForStart();
//        runtime.reset();
//
//        // run until the end of the match (driver presses STOP)
//        while (opModeIsActive()) {
//            double max;
//            if(gamepad1.left_trigger>0.1)
//                im.setPower(gamepad1.left_trigger);
//            else if( gamepad1.right_trigger>0.2)
//                im.setPower(-gamepad1.right_trigger);
//            else
//                im.setPower(0);
//
////            if(gamepad1.rightBumperWasPressed()) {
////                turretMotor.setPower(0.5);
////            }
////
////            if(gamepad1.leftBumperWasPressed()) {
////                launchMotor2.setPower(1);
////            }
//            double axial   = -gamepad1.left_stick_y;
//            double lateral =  gamepad1.left_stick_x;
//            double yaw     =  gamepad1.right_stick_x;
//
//            double leftFrontPower  = axial + lateral + yaw;
//            double rightFrontPower = axial - lateral - yaw;
//            double leftBackPower   = axial - lateral + yaw;
//            double rightBackPower  = axial + lateral - yaw;
//
//            max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
//            max = Math.max(max, Math.abs(leftBackPower));
//            max = Math.max(max, Math.abs(rightBackPower));
//
//            if (max > 1.0) {
//                leftFrontPower  /= max;
//                rightFrontPower /= max;
//                leftBackPower   /= max;
//                rightBackPower  /= max;
//            }
//
//            // Send calculated power to wheels
//            lf.setPower(leftFrontPower);
//            rf.setPower(rightFrontPower);
//            lb.setPower(leftBackPower);
//            rb.setPower(rightBackPower);
//
//            // Show the elapsed game time
//            telemetry.addData("Status", "Run Time: " + runtime.toString());
//            telemetry.update();
//        }
//    }}