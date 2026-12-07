
package org.firstinspires.ftc.teamcode.comp.tele;

import static org.firstinspires.ftc.teamcode.configs.Configuration.ramp2;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.configs.Configuration;
import org.firstinspires.ftc.teamcode.configs.LaunchSystem;
import org.firstinspires.ftc.teamcode.configs.LimelightController;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@TeleOp
public class TeleBioBlue extends OpMode {
    private boolean blue=true;
    private boolean tilt;
    private Follower follower;
    private LaunchSystem launchSystem;
    private Configuration config;
    private Limelight3A limelight;
    private boolean isDown=false;
    public static Pose startPose;
    public enum State { PIKCUP, LAUNCH }
    public State state = State.PIKCUP;

    public static double angle = 0.3;
    public static double ramp = 0.4;
    public static double speed = 1500;
    public boolean idle = true;
    public static Servo marco, ramp1, ramp2;
    public double rampPos;
    public static boolean testing = false;
    public static double angleOffset = 0;
    public static double rampDown = 0.115, rampUp = 0.685, passBall = 0.5;

    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(131, 45, Math.toRadians(180)));
        follower.update();
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(7);
        limelight.start();
        config = new Configuration(hardwareMap);

        if (follower.getPose().getY() < 70)
            launchSystem = new LaunchSystem(config, LaunchSystem.blueHiveDown);
        else
            launchSystem = new LaunchSystem(config, LaunchSystem.blueHiveUp);

        this.marco = config.marco;
        this.ramp1 = config.ramp1;
        this.ramp2 = config.ramp2;
        angleOffset = 0;
        angle=0.3;
        ramp = rampUp;
        marco.setPosition(angle);
        ramp1.setPosition(ramp);
        ramp2.setPosition(ramp);
    }

    @Override
    public void start() {
        follower.startTeleOpDrive();
        config.ramp1.setPosition(rampUp);
        config.ramp2.setPosition(rampUp);
    }

    @Override
    public void loop() {
        rampPos = ramp2.getPosition();
        ramp(isDown);

        follower.update();
        tilt = LimelightController.checkTilt(limelight, blue, telemetry);
        follower.setTeleOpDrive(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x * 0.5,
                true
        );

        if (gamepad1.shareWasPressed())
            testing = !testing;

        // Update Turret and Shooting Logic
        stateMachine();

        launchSystem.updateTurret(
                follower.getPose(),
                follower.getVelocity().getXComponent(),
                follower.getVelocity().getYComponent()
        );

        // Turret offset controls
        if (gamepad1.bWasPressed())
            launchSystem.adjustOffset(4);

        if (gamepad1.touchpadWasPressed()) {
            if(isDown) isDown=false;
            else isDown=true;
            //isDown=!isDown;
        }

        if (gamepad1.xWasPressed())
            launchSystem.adjustOffset(-4);

        // Speed controls
        if (gamepad1.dpadUpWasPressed())
            speed += 50;

        if (gamepad1.dpadDownWasPressed())
            speed -= 50;

        // Hood angle controls
        if (gamepad1.dpadRightWasPressed()) {
            if (testing) {
                angle += 0.02;
//                rampPos += 0.02;

            } else {
                angleOffset += 0.02;
            }
        }

        if (gamepad1.dpadLeftWasPressed()) {
            if (testing) {
                angle -= 0.02;
//                rampPos -= 0.02;
            } else {
                angleOffset -= 0.02;
            }
        }

        // Limit servo position
        angle = Range.clip(angle, 0.2, 0.55);
        rampPos = Range.clip(rampPos, 0.1, 0.685);

        if (config.intakeMotor.isOverCurrent())
            gamepad1.rumbleBlips(3);

        if (gamepad1.rightBumperWasPressed()) {
            follower.setPose(new Pose(133, 133, Math.toRadians(0)));
            launchSystem.manualZeroTurret();
        }

        double currentDist =
                launchSystem.returnDistance(follower.getPose());

//        if(!testing) {
            if (follower.getPose().getY() < 70) {
                speedCalculator(
                        currentDist,
                        follower.getVelocity().getXComponent(),
                        follower.getVelocity().getYComponent(),
                        follower.getPose(),
                        LaunchSystem.blueHiveDown
                );
            } else {
                speedCalculator(
                        currentDist,
                        follower.getVelocity().getXComponent(),
                        follower.getVelocity().getYComponent(),
                        follower.getPose(),
                        LaunchSystem.blueHiveUp
                );
            }
//        }
        // Servo control
        if (!launchSystem.isLaunching()) {
            if (testing) {
                marco.setPosition(angle);
            } else {
                marco.setPosition(angleCalculator(currentDist));
            }
        }

        displayData();
    }

    public void stateMachine() {
        if (gamepad1.aWasPressed()) {
            launchSystem.toggleTracking();
        }

        if (follower.getPose().getY() > 70)
            launchSystem.setGoalPose(LaunchSystem.blueHiveUp);
        else
            launchSystem.setGoalPose(LaunchSystem.blueHiveDown);

        switch (state) {
            case PIKCUP:
                if (gamepad1.leftBumperWasPressed())
                    idle = !idle;

                if (idle)
                    launchSystem.idle();
                else
                    launchSystem.fullStop();

                if (gamepad1.left_trigger > 0.1)
                    config.intakeMotor.setPower(gamepad1.left_trigger);
                else if (gamepad1.right_trigger > 0.2)
                    config.intakeMotor.setPower(-gamepad1.right_trigger);
                else
                    config.intakeMotor.setPower(0);

                if (gamepad1.yWasPressed()) {
                    state = State.LAUNCH;
                    launchSystem.start(speed);
                }
                break;

            case LAUNCH:
                if (launchSystem.update(
                        launchSystem.returnDistance(follower.getPose()),
                        speed
                )) {
                    state = State.PIKCUP;
                    gamepad1.rumbleBlips(3);
                }
                break;
        }
    }

    public void displayData() {
        telemetry.addData("--- TURRET ---", "");
        telemetry.addData(
                "Mode",
                launchSystem.isTracking() ? "AUTO-AIM" : "MANUAL/RESET"
        );
        telemetry.addData(
                "Target Deg",
                "%.2f",
                launchSystem.getTargetDeg(follower.getPose())
        );
        telemetry.addData(
                "Current Deg",
                "%.2f",
                launchSystem.getCurrentDeg()
        );
        telemetry.addData("Offset (Ticks)", launchSystem.turretOffsetDeg);

        telemetry.addData("--- LOCALIZATION ---", "");
        telemetry.addData(
                "Heading",
                "%.2f Deg",
                Math.toDegrees(follower.getPose().getHeading())
        );
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData(
                "distance",
                launchSystem.returnDistance(follower.getPose())
        );

        telemetry.addData("--- FLYWHEEL ---", "");
        telemetry.addData("Servo angle", angle);
        telemetry.addData("Servo ramp", ramp);
        telemetry.addData("Angle offset", angleOffset);
        telemetry.addData("Velocity", "%.0f / %.0f",
                launchSystem.getVelocity(), speed);

        double velocityRPM=(launchSystem.getVelocity()*60)/28;
        double speedRPM=(speed*60)/28;
        Telemetry.Item velocity = telemetry.addData("Velocity", "%.0f RPM / %.0f RPM",
                velocityRPM, speedRPM);

        /**/
        telemetry.addData("Amperi Motor1: ",
                config.launchMotor1.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Amperi Motor2: ",
                config.launchMotor2.getCurrent(CurrentUnit.AMPS));

        telemetry.addData("Volti Motor1: ",
                config.launchMotor1.getMode());
        telemetry.addData("Volti Motor2: ",
                config.launchMotor2.getMode());

        telemetry.addData(
                "Current",
                config.intakeMotor.getCurrent(CurrentUnit.AMPS)
        );
        telemetry.addData("Testing", testing);
        telemetry.addData("lm1:", launchSystem.getVelocity1());
        telemetry.addData("lm2:", launchSystem.getVelocity2());
        telemetry.addData("lm1 power:", config.launchMotor1.getPower());
        telemetry.addData("case:", state);
        telemetry.addData("Tilt: ", tilt);
        telemetry.addData("Ramp down: ", isDown);
        telemetry.addData("Ramp pos: ", rampPos);
        telemetry.addData("ok:", launchSystem.ok);
        telemetry.update();
    }

    public void toggleRamp(){

    }
    public static double angleCalculator(double x) {
        if (!testing)
            angle = -0.00000773333*x*x*x*x+0.00134933*x*x*x-0.0868067*x*x+2.43927*x-24.8+angleOffset;

        angle = Range.clip(angle, 0.2, 0.55);
        return angle;
    }

    public static double speedVelocityGain = 3;

    public static void speedCalculator(double x) {
        speed = 0.00536*x*x*x*x-0.967733*x*x*x+64.286*x*x-1853.90667*x+21397+35;
        LaunchSystem.idleVelocity = speed;
    }

    public static void speedCalculator(
            double x,
            double robotVelX,
            double robotVelY,
            Pose robotPose,
            Pose goalPose
    ) {
        if (!testing)
            speed = 0.00536*x*x*x*x-0.967733*x*x*x+64.286*x*x-1853.90667*x+21397+35;

        double dx = goalPose.getX() - robotPose.getX();
        double dy = goalPose.getY() - robotPose.getY();
        double dist = Math.hypot(dx, dy);

        if (dist > 0) {
            double velTowardGoal =
                    (robotVelX * dx + robotVelY * dy) / dist;

            speed -= velTowardGoal * speedVelocityGain;
        }

        LaunchSystem.idleVelocity = speed - speedDifference;
        speed = Range.clip(speed, 50, 5000);
    }

    public static double speedDifference = 150;
    public Pose getPose() {
        return follower.getPose();
    }

    public void ramp(boolean isDown){
        if(isDown && rampPos>=0.1){
            rampPos-=0.07;
            config.ramp1.setPosition(rampPos);
            config.ramp2.setPosition(rampPos);
        }
        else if(!isDown && rampPos <=0.625){
            rampPos+=0.07;
            config.ramp1.setPosition(rampPos);
            config.ramp2.setPosition(rampPos);
        }
        /*
        if(isDown && rampPos>=0.1) rampPos+=0.07;

        else if(!isDown && rampPos <=0.625) rampPos+=0.07;

        config.ramp1.setPosition(rampPos);
        config.ramp2.setPosition(rampPos);

         */
    }


}
