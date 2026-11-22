// vede camera cand incepe sa arunce
// 2 secunde wait pentru floare
// 6 secunde wait cu intake pornit in fata florii
package org.firstinspires.ftc.teamcode.comp.auto;

import static org.firstinspires.ftc.teamcode.comp.auto.AutoRedTest.speedCalculatorAuto;
import static org.firstinspires.ftc.teamcode.configs.LaunchSystem.holdBall;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import org.firstinspires.ftc.teamcode.configs.LimelightController;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.configs.Configuration;
import org.firstinspires.ftc.teamcode.configs.LaunchSystem;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.comp.tele.TeleBioRed;
@Configurable
@Autonomous(name = "Auto Red Down 1")
public class AutoRedDown1 extends OpMode {

    private Follower follower;
    private boolean blue=false;
    private boolean tilt;
    private Timer pathTimer;
    private int pathState = 0;
    static double speedAuto;
    //    private final Pose startPose = new Pose(9, 9, Math.toRadians(180));
//    private final Pose scorePose = new Pose(83, 21, Math.toRadians(70));
//    private final Pose lineup = new Pose(132, 35.5, Math.toRadians(0));
//    private final Pose pickupPose = new Pose(125, 35.5, Math.toRadians(0));
//    private final Pose bottomPose = new Pose(135, 9.5, Math.toRadians(0)); // x 135
//    private final Pose gatePickup = new Pose(135, 20, Math.toRadians(0));
    private double angle=0;
    private Limelight3A limelight;
    private final Pose start = new Pose(62.5, 133, Math.toRadians(180));
    private final Pose flower2 = new Pose(50,128, Math.toRadians(110));
    private final Pose collect1  = new Pose(56,118, Math.toRadians(-90));
    private final Pose launchCollect  = new Pose(56,113, Math.toRadians(-90));
    private final Pose parking1 = new Pose(8, 118, Math.toRadians(0));



    private Configuration configuration;
    private boolean hasStartedLaunch = false;
    //    private boolean failsafe = false;
    private LaunchSystem launchSystem;
    private PathChain flowerB, collect, launchDown, parking; //la floareB ia si bile le si arunca

    private ElapsedTime launchTimer = new ElapsedTime();

    public void buildPaths() {

        flowerB = follower.pathBuilder()
                .addPath(new BezierCurve(start, new Pose(66, 107), flower2))
//                .addParametricCallback(0.9, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .addParametricCallback(0.5, ()-> configuration.intakeMotor.setPower(1))
                // rampa ( WIP )
                .setLinearHeadingInterpolation(start.getHeading(), flower2.getHeading())
                .build();

        collect = follower.pathBuilder()
                .addPath(new BezierCurve(flower2, new Pose(67, 127), collect1))
                .addParametricCallback(0.7, () -> configuration.intakeMotor.setPower(1))
//                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .setLinearHeadingInterpolation(flower2.getHeading(), collect1.getHeading())
                .build();
//        launchDown = follower.pathBuilder()
//                .addPath(new BezierLine(collect1, launchCollect))
////                    .addTemporalCallback(2000, () ->{
////                        failsafe = true;
////                    })
//                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(0.1))
//                .setLinearHeadingInterpolation(collect1.getHeading(), launchCollect.getHeading())
//                .build();

        parking = follower.pathBuilder()
                .addPath(new BezierLine(collect1, parking1))
//                .addParametricCallback(0.6, () -> configuration.intakeMotor.setPower(0))
//                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(0))
                .setLinearHeadingInterpolation(collect1.getHeading(), parking1.getHeading())
                .build();
    }
    @Override
    public void loop() {
        follower.update();
        launchSystem.updateTurret(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent());

        double currentDist = launchSystem.returnDistance(follower.getPose());
        angle = TeleBioRed.angleCalculator(currentDist);
        configuration.marco.setPosition(angle);
        tilt = LimelightController.checkTilt(limelight, blue, telemetry);
        autonomousPathUpdate();
        telemetry.addData("x: ", follower.getPose().getX());
        telemetry.addData("y: ", follower.getPose().getY());
        telemetry.addData("Angle:", angle);
        telemetry.addData("Velocity", "%.0f / %.0f",
                launchSystem.getVelocity(), speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())));
        telemetry.addData("Launch Timer: ", launchTimer.seconds());
        telemetry.addData("Path State", pathState);
        telemetry.addData("Distance: ", currentDist);
        telemetry.update();
    }
    public void autonomousPathUpdate() {
        switch(pathState) {
            case 0:
                launchSystem.toggleTracking(); // on
                launchSystem.start(speedAuto);
                launchTimer.reset();
                hasStartedLaunch = true;
                if(tilt) {
                    setPathState(1);
                }
                break;

            case 1:
                if (!follower.isBusy()) {
                    follower.update();
                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) { // this is shooting
                        follower.setMaxPower(1);
                        follower.followPath(flowerB);
                        hasStartedLaunch= false;
                        launchTimer.reset();
                        setPathState(2);
                    } // trage -> floare
                }
                break;
            case 2:
                if (!follower.isBusy() ) {
                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                        launchSystem.start(speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())));
                        hasStartedLaunch = true;
                    } // trage floare
                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()),  speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
                        if (launchTimer.seconds() > 2.067) {
                            follower.setMaxPower(1);
                            follower.followPath(collect);
                            hasStartedLaunch = false;
                            launchTimer.reset();
                            setPathState(3);
                        }
                    }
                }
                break;
            case 3:
                if (!follower.isBusy() && launchTimer.seconds() > 6.0007) {
                    configuration.intakeMotor.setPower(0);
                            launchTimer.reset();
                            setPathState(4);
                    }
                break;
            case 4:
                if (!follower.isBusy() && launchTimer.seconds()<15) {
                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                        launchSystem.start(speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())));
                        hasStartedLaunch = true;
                    }
                        if(tilt){
                            if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
                                follower.setMaxPower(1);
                                follower.followPath(parking);
                                hasStartedLaunch = false;
                                launchSystem.toggleTracking();//off
                                setPathState(5);
                            }
                        }
                }
                else if(!follower.isBusy()){
                    follower.setMaxPower(1);
                    hasStartedLaunch = false;
                    follower.followPath(parking);
                    launchSystem.toggleTracking();//off
                    setPathState(5);
                }
                break;
            case 5:
                if(!follower.isBusy()){
                    launchTimer.reset();
                    launchSystem.setGoalPose(new Pose(49,121));
                    launchSystem.toggleTracking();
                    if(launchTimer.milliseconds()>800){
                        setPathState(-1);
                    }
                }
        }
    }

    public void setPathState(int state) {
        pathState = state;
        pathTimer.resetTimer();
    }
    public static double speedCalculatorAuto(double x) {
        speedAuto = 0.0656205*(x*x)+0.27891*x+1773.22671+35;
        LaunchSystem.idleVelocity = speedAuto;
        return speedAuto;
    }
    @Override
    public void init() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(5);
        limelight.start();
        pathTimer = new Timer();
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(start);
        launchSystem = new LaunchSystem(new Configuration(hardwareMap), LaunchSystem.redHiveUp);
        launchSystem.setGoalPose(LaunchSystem.redHiveDown);
        configuration.marco.setPosition(0.3);
        configuration.stopper.setPosition(holdBall);
        buildPaths();
    }

    @Override
    public void init_loop() {
        follower.update();
        double currentDist = launchSystem.returnDistance(follower.getPose());
        telemetry.addData("x: ", follower.getPose().getX());
        telemetry.addData("y: ", follower.getPose().getY());
        telemetry.addData("Distance: ", currentDist);
        telemetry.update();
    }

    @Override
    public void start() {
        setPathState(0);
    }



    public static void speedCalculator(double x) {
        speedAuto = 0.0656205 * (x * x) + 0.27891 * x + 1773.22671 + 35;
        LaunchSystem.idleVelocity = speedAuto;
    }
    @Override
    public void stop(){
        TeleBioRed.startPose = follower.getPose();
    }

//    public void
}
