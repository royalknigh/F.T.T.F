
package org.firstinspires.ftc.teamcode.comp.auto.biobuzz;

import static org.firstinspires.ftc.teamcode.comp.tele.TeleBioRed.rampUp;
import static org.firstinspires.ftc.teamcode.configs.Configuration.ramp2;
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
    public boolean isDown;
    public double rampPos;
    private int pathState = 0;
    public boolean endTracking=false;
    static double speedAuto;
    //    private final Pose startPose = new Pose(9, 9, Math.toRadians(180));
//    private final Pose scorePose = new Pose(83, 21, Math.toRadians(70));
//    private final Pose lineup = new Pose(132, 35.5, Math.toRadians(0));
//    private final Pose pickupPose = new Pose(125, 35.5, Math.toRadians(0));
//    private final Pose bottomPose = new Pose(135, 9.5, Math.toRadians(0)); // x 135
//    private final Pose gatePickup = new Pose(135, 20, Math.toRadians(0));
    private double angle=0;
    private Limelight3A limelight;
    private final Pose start = new Pose(31, 133, Math.toRadians(0));
    private final Pose flower2 = new Pose(47,132, Math.toRadians(90));
    private final Pose launchDown = new Pose(41,115, Math.toRadians(0));
    private final Pose verificationPoint  = new Pose(37,110, Math.toRadians(0));
    private final Pose launchCollect  = new Pose(61,133, Math.toRadians(90));
    private final Pose parking1 = new Pose(9, 117, Math.toRadians(0));



    private Configuration configuration;
    private boolean hasStartedLaunch = false;
    //    private boolean failsafe = false;
    private LaunchSystem launchSystem;
    private PathChain flowerB, launchFlowerB, verificationTilt, collect, parking;

    private ElapsedTime launchTimer = new ElapsedTime();
    private ElapsedTime launchTimer1= new ElapsedTime();

    public void buildPaths() {

        flowerB = follower.pathBuilder()
                .addPath(new BezierCurve(start, new Pose(24, 81), flower2))
//                .addParametricCallback(0.9, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .addParametricCallback(0.4, ()-> configuration.intakeMotor.setPower(1))
                // rampa ( WIP )
                .addParametricCallback(0, () -> isDown=true)

                .setLinearHeadingInterpolation(start.getHeading(), flower2.getHeading())
                .build();

        launchFlowerB = follower.pathBuilder()
                .addPath(new BezierLine(flower2, launchDown))
//                .addParametricCallback(0.9, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .addParametricCallback(0.4, ()-> configuration.intakeMotor.setPower(0))
                // rampa ( WIP )
                .addParametricCallback(0.45, () -> isDown=false)

                .setLinearHeadingInterpolation(flower2.getHeading(), launchDown.getHeading())
                .build();

        verificationTilt = follower.pathBuilder()
                .addPath(new BezierLine(launchDown, verificationPoint))
//                .addParametricCallback(0.9, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .addParametricCallback(0.4, ()-> configuration.intakeMotor.setPower(0))

                .setLinearHeadingInterpolation(launchDown.getHeading(), verificationPoint.getHeading())
                .build();


        collect = follower.pathBuilder()
                .addPath(new BezierCurve(verificationPoint, new Pose(59, 107), launchCollect))
                .addParametricCallback(0.5, () -> configuration.intakeMotor.setPower(1))
//                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .setLinearHeadingInterpolation(verificationPoint.getHeading(), launchCollect.getHeading())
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
                .addPath(new BezierCurve(launchCollect, new Pose(60,107), parking1))
//                .addParametricCallback(0.6, () -> configuration.intakeMotor.setPower(0))
//                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(0))
                .setLinearHeadingInterpolation(launchCollect.getHeading(), parking1.getHeading())
                .build();
    }
    @Override
    public void loop() {
        rampPos = ramp2.getPosition();
        ramp(isDown);
        follower.update();
        launchSystem.updateTurret(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent());
        double currentDist = launchSystem.returnDistance(follower.getPose());
        angle = TeleBioRed.angleCalculator(currentDist);
        configuration.marco.setPosition(angle);
        autonomousPathUpdate();
        if (!endTracking) {
            if (follower.getPose().getY() > 70)
                launchSystem.setGoalPose(LaunchSystem.redHiveDownAuto);
            else
                launchSystem.setGoalPose(LaunchSystem.redHiveUpAuto);
        }
        else{
            launchSystem.setGoalPose(new Pose(24, 117));
        }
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

    //dace e tilt trage -> se duce la floare
    //ia bilele din floare -> se duce in launchFlowerB si trage
    //launchFlowerB -> verificationTilt (sta pana cand !tilt(inseamna ca au cazut bilele si se duce sa le ieie))
    //verificationTilt -> collect
    //collect -> parking


    public void autonomousPathUpdate() {
        switch(pathState) {
            case 0:
                launchTimer1.reset(); //se reseteaza doar o data la inceput
                launchSystem.toggleTracking(); // on
                launchSystem.start(speedAuto);
                launchTimer.reset();
                hasStartedLaunch = true;
                setPathState(1);
                break;

            case 1:
                if (!follower.isBusy()) {
                    tilt = LimelightController.checkTilt(limelight, blue, telemetry);
                    if(tilt && launchTimer1.seconds() < 27){
                    follower.update();
                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) { // this is shooting
                        follower.setMaxPower(1);
                        follower.followPath(flowerB);
                        hasStartedLaunch= false;
                        launchTimer.reset();
                        setPathState(2);
                    }
                    } // trage -> floare
                        else if(launchTimer1.seconds()>=27){
                            follower.setMaxPower(1);
                            endTracking=true;

                        follower.followPath(parking);
                        setPathState(-1);
                    }
                }
                break;
            case 2:
                if (!follower.isBusy() ) {
                    if(launchTimer1.seconds() < 27) {
                   /*     if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                            launchSystem.start(speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())));
                            hasStartedLaunch = true;
                        } // trage floare*/

                        //hasStartedLaunch = false;
                        follower.setMaxPower(1);
                        follower.followPath(launchFlowerB);
                        launchTimer.reset();
                        setPathState(3);



                    }
                    else if(launchTimer1.seconds()>=27){
                        follower.setMaxPower(1);
                        endTracking=true;
                        follower.followPath(parking);
                        setPathState(-1);}
                }
                break;
            case 3:
                if (!follower.isBusy() && launchTimer.seconds()>1.5) {

                    if(launchTimer1.seconds()< 27)
                        if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) { // this is shooting
                       launchTimer.reset();
                            follower.setMaxPower(1);
                            follower.followPath(verificationTilt);
                            setPathState(4);}


                        else if(launchTimer1.seconds()>=27){
                        follower.setMaxPower(1);
                            endTracking=true;
                            follower.followPath(parking);
                        setPathState(-1);}
                }
                break;


            case 4:
                if (!follower.isBusy()) {
                    if(launchTimer1.seconds()< 25) {
                        if (!tilt) {
                            follower.setMaxPower(1);
                            follower.followPath(collect);
                            setPathState(5);
                            launchTimer.reset();


                        }

                    }
                    else{
                        follower.setMaxPower(1);
                        endTracking=true;

                        follower.followPath(parking);
                        setPathState(-1);}
                    }
                break;


            case 5:
                if (!follower.isBusy() && launchTimer.seconds()>0.5) {
                        follower.setMaxPower(1);
                    endTracking=true;

                    follower.followPath(parking);
                        setPathState(-1);
                }
        }
    }

    public void setPathState(int state) {
        pathState = state;
        pathTimer.resetTimer();
    }
    public static double speedCalculatorAuto(double x) {
        speedAuto =  0.00536*x*x*x*x-0.967733*x*x*x+64.286*x*x-1853.90667*x+21397+35;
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
        launchSystem = new LaunchSystem(new Configuration(hardwareMap), LaunchSystem.redHiveDown);
        launchSystem.setGoalPose(LaunchSystem.redHiveDown);
        configuration.marco.setPosition(0.3);
        configuration.ramp1.setPosition(rampUp);
        configuration.ramp2.setPosition(rampUp);
        rampPos=ramp2.getPosition();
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

    public void ramp(boolean isDown){
        if(isDown && rampPos>=0.15){
            rampPos=rampPos-0.07;
            configuration.ramp1.setPosition(rampPos);
            ramp2.setPosition(rampPos);
        }
        else if(!isDown && rampPos <=0.625){
            rampPos=rampPos+0.07;
            configuration.ramp1.setPosition(rampPos);
            ramp2.setPosition(rampPos);
        }
    }

    public static void speedCalculator(double x) {
        speedAuto = 0.00536*x*x*x*x-0.967733*x*x*x+64.286*x*x-1853.90667*x+21397+35;
        LaunchSystem.idleVelocity = speedAuto;
    }
    @Override
    public void stop(){
        TeleBioRed.startPose = follower.getPose();
    }

//    public void
}
