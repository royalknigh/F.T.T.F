package org.firstinspires.ftc.teamcode.noncomp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name="Simple Servo", group = "Tuning")
public class ServoControl extends LinearOpMode {

    private Servo servo, servo1;
    private DcMotor motor;
    private double position =0.5, position1 = 0.5;
    private DcMotor Intake;
    private ElapsedTime timer = new ElapsedTime();

    @Override
    public void runOpMode() {
        servo1 = hardwareMap.get(Servo.class, "marco");
        servo = hardwareMap.get(Servo.class, "stopper");
        Intake = hardwareMap.get(DcMotor.class, "im");

        waitForStart();
int n=1;
        while (opModeIsActive()) {
                switch(n){
                    case 1:
                        servo.setPosition(0.3);
                        if(gamepad1.squareWasPressed()) n=2;
                        if(gamepad1.xWasPressed()) {
                            n = 3;
                            timer.reset();
                        }
                        Intake.setPower(0);
                        break;

                    case 2:
//                        motor.setPower(0.8);
                        servo.setPosition(0.5);
                        if(gamepad1.triangleWasPressed()) n=1;
                        if(gamepad1.xWasPressed()) {
                            n = 3;
                            timer.reset();

                        }
                        Intake.setPower(0.5);
                        break;

                    case 3:
                        if(timer.milliseconds()>0 && timer.milliseconds()<100) servo.setPosition(0.31);
                        else if(timer.milliseconds()>100 && timer.milliseconds()<200) servo.setPosition(0.42);
                        else if(timer.milliseconds()>200 && timer.milliseconds()<300) servo.setPosition(0.55);
                        if(timer.milliseconds()>300) timer.reset();
                        if(gamepad1.triangleWasPressed()) n=1;
                        if(gamepad1.squareWasPressed())n=2;
                        Intake.setPower(-0.5);
                        break;


            }
            telemetry.addData("stagiu: ", n);
            telemetry.addData ("Servo: ", servo.getPosition());
            telemetry.addData ("Servo 1: ", servo1.getPosition());
            telemetry.addData("Motor DC: ", Intake.getPower());
            telemetry.update();
            /*
            if(-gamepad1.right_stick_y>0)
                position=position+0.1;

                        if(-gamepad1.right_stick_y<0)
                            position=position-0.1;*/

//            servo.setPosition(position);
//            servo1.setPosition(position1);
//            telemetry.addData("position", position);
//            telemetry.addData("position1", position1);
//            telemetry.update();
        }
    }
}





