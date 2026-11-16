//package org.firstinspires.ftc.teamcode.comp.auto;
//
//import static org.firstinspires.ftc.teamcode.configs.LaunchSystem.blueGoalPose;
//
//import com.pedropathing.follower.Follower;
//import com.pedropathing.geometry.BezierCurve;
//import com.pedropathing.geometry.BezierLine;
//import com.pedropathing.geometry.Pose;
//import com.pedropathing.paths.PathChain;
//import com.pedropathing.util.Timer;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.Disabled;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import org.firstinspires.ftc.teamcode.configs.Configuration;
//import org.firstinspires.ftc.teamcode.configs.LaunchSystem;
//import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
//import org.firstinspires.ftc.teamcode.comp.tele.Tele;
//@Autonomous(name = "Auto Blue Short")
//public class AutoBlueShort extends OpMode {
//
//    private Follower follower;
//    private Timer pathTimer;
//    private ElapsedTime getOpenGateTimer = new ElapsedTime();
//    private Timer openGateTimer;
//    private int pathState = 0;
//    private boolean hasStartedLaunch = false;
//
//    // --- Poses ---
//    private final Pose startPose = new Pose(34, 136.5, Math.toRadians(180));
//    private final Pose scorePose = new Pose(50, 86, Math.toRadians(180));
//
//    private final Pose fisrtLinePose = new Pose(48, 84, Math.toRadians(180));
//    private final Pose pickup1Pose = new Pose(17, 84, Math.toRadians(180));
//
//    private final Pose secondLinePose = new Pose(48, 62, Math.toRadians(180));
//    private final Pose parkPose = new Pose(48, 62, Math.toRadians(120));
//    private final Pose pickup2Pose = new Pose(10, 62, Math.toRadians(180));
//    private final Pose openGatePose = new Pose(15, 69, Math.toRadians(180));
//
//    private final Pose thirdLinePose = new Pose(48, 38, Math.toRadians(180));
//    private final Pose pickup3Pose = new Pose(10, 38, Math.toRadians(180));
//
//    private final Pose human = new Pose(5, 10, Math.toRadians(230));
//
//    private Configuration configuration;
//    private LaunchSystem launchSystem;
//
//    private PathChain scorePreload, alignRow1, pickupRow1, score1, alignRow2, pickupRow2,
//            openGate, score2, alignRow3, pickupRow3, score3, park, humanPickup;
//
//    @Override
//    public void init() {
//        pathTimer = new Timer();
//        follower = Constants.createFollower(hardwareMap);
//        follower.setStartingPose(startPose);
//
//        configuration = new Configuration(hardwareMap);
//        launchSystem = new LaunchSystem(new Configuration(hardwareMap), blueGoalPose);
//        buildPaths();
//    }
//
//    @Override
//    public void start() {
//         // Ensure turret is aiming
//        launchSystem.idle();
//        setPathState(0);
//    }
//
//    @Override
//    public void loop() {
//        follower.update();
//
//        // Target calculations
//        launchSystem.updateTurret(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent());
//
//        double currentDist = launchSystem.returnDistance(follower.getPose());
//        Tele.speedCalculator(currentDist);
//        configuration.marco.setPosition(Tele.angleCalculator(currentDist));
//
//        autonomousPathUpdate();
//
//        telemetry.addData("Path State", pathState);
//        telemetry.addData("Velo", "%.0f / %.0f", launchSystem.getVelocity(), Tele.speed);
//        telemetry.addData("Target Pose", "48, 85");
//        telemetry.update();
//    }
//
//    public void autonomousPathUpdate() {
//        switch (pathState) {
//            case 0: // Preload Path
//                if(!follower.isBusy()) {
//                    follower.followPath(scorePreload);
//                    follower.setMaxPower(1);
//                    hasStartedLaunch = false;
//                    setPathState(1);
//                }
//                break;
//
//            case 1: // Preload Launch
//                if(!follower.isBusy()) {
//                    if(!hasStartedLaunch) {
//                        launchSystem.start(Tele.speed);
//                        hasStartedLaunch = true;
//                        launchSystem.toggleTracking();
//                    }
//                    if(launchSystem.update(launchSystem.returnDistance(follower.getPose()), Tele.speed)) {
//                        follower.followPath(alignRow1);
//                        hasStartedLaunch = false;
//                        launchSystem.toggleTracking();
//                        setPathState(2);
//                    }
//                }
//                break;
//
//            case 2: // Align 1 -> Pickup 1
//                if(!follower.isBusy()) {
//                    follower.followPath(pickupRow1);
//                    configuration.intakeMotor.setPower(1);
//                    setPathState(3);
//                }
//                break;
//
//            case 3: // Pickup 1 -> Score 1
//                if(!follower.isBusy()) {
//                    follower.setMaxPower(0.65);
//                    follower.followPath(score1);
//                    hasStartedLaunch = false;
//                    setPathState(4);
//                }
//                break;
//
//            case 4: // Score 1 Launch
//                if(!follower.isBusy()) {
//                    if(!launchSystem.isLaunching() && !hasStartedLaunch) {
//                        launchSystem.toggleTracking();
//                        launchSystem.start(Tele.speed);
//                        hasStartedLaunch = true;
//                    }
//                    if(launchSystem.update(launchSystem.returnDistance(follower.getPose()), Tele.speed)) {
//                        follower.setMaxPower(1);
//                        follower.followPath(alignRow2);
//                        hasStartedLaunch = false;
//                        launchSystem.toggleTracking();
//                        setPathState(5);
//                    }
//                }
//                break;
//
//            case 5: // Align 2 -> Pickup 2
//                if(!follower.isBusy()) {
//                    follower.setMaxPower(0.8);
//                    follower.followPath(pickupRow2);
//                    configuration.intakeMotor.setPower(1);
//                    setPathState(6);
//                }
//                break;
//
//            case 6: // Pickup 2 -> Gate
//                if(!follower.isBusy()) {
//
//                    follower.followPath(openGate);
//                    follower.setMaxPower(1);
//                    setPathState(7);
//                    getOpenGateTimer.reset();
//                }
//                break;
//
//            case 7: // Gate -> Score 2
//                if(!follower.isBusy() && getOpenGateTimer.seconds()>2.3) {
//
//                    follower.followPath(score2);
//                    follower.setMaxPower(1);
//                    hasStartedLaunch = false;
//
//                    setPathState(8);
//                }
//                break;
//
//            case 8: // Score 2 Launch
//                if(!follower.isBusy()) {
//                    if(!launchSystem.isLaunching() && !hasStartedLaunch) {
//                        launchSystem.start(Tele.speed);
//                        launchSystem.toggleTracking();
//                        hasStartedLaunch = true;
//                    }
//                    if(launchSystem.update(launchSystem.returnDistance(follower.getPose()), Tele.speed)) {
//                        follower.followPath(alignRow3);
//                        hasStartedLaunch = false;
//                        launchSystem.toggleTracking();
//                        setPathState(9);
//                    }
//                }
//                break;
//
//            case 9: // Align 3 -> Pickup 3
//                if(!follower.isBusy()) {
//                    follower.setMaxPower(0.8);
//                    follower.followPath(pickupRow3);
//                    configuration.intakeMotor.setPower(1);
//                    setPathState(10);
//                }
//                break;
//
//            case 10: // Pickup 3 -> Score 3
//                if(!follower.isBusy()) {
//                    follower.setMaxPower(1);
//                    follower.followPath(score3);
//                    hasStartedLaunch = false;
//                    setPathState(11);
//                }
//                break;
//
//            case 11: // Score 3 Launch
//                if(!follower.isBusy()) {
//                    if(!launchSystem.isLaunching() && !hasStartedLaunch) {
//                        launchSystem.start(Tele.speed); // Fixed high speed for last shot
//                        launchSystem.toggleTracking();
//                        hasStartedLaunch = true;
//                    }
//                    if(launchSystem.update(launchSystem.returnDistance(follower.getPose()), Tele.speed)) {
//                        follower.setMaxPower(1);
//                        follower.followPath(humanPickup);
//                        launchSystem.toggleTracking();
//                        hasStartedLaunch = false;
//                        setPathState(12);
//                    }
//                }
//                break;
//            case 12: // Score 3 Launch
//                if(!follower.isBusy()) {
//                    if(!launchSystem.isLaunching() && !hasStartedLaunch) {
//                        launchSystem.start(Tele.speed); // Fixed high speed for last shot
//                        launchSystem.toggleTracking();
//                        hasStartedLaunch = true;
//                    }
//                    if(launchSystem.update(launchSystem.returnDistance(follower.getPose()), Tele.speed)) {
//                        follower.followPath(park);
//                        launchSystem.toggleTracking();
//                        hasStartedLaunch = false;
//                        setPathState(-1);
//                    }
//                }
//                break;
//        }
//    }
//
//    public void setPathState(int state) {
//        pathState = state;
//        pathTimer.resetTimer();
//    }
//
//    public void buildPaths() {
//        scorePreload = follower.pathBuilder()
//                .addPath(new BezierLine(startPose, scorePose))
//                .setLinearHeadingInterpolation(startPose.getHeading(), scorePose.getHeading())
////                .addParametricCallback(0.3, () -> launchSystem.adjustOffset(-2))
//                .build();
//
//        alignRow1 = follower.pathBuilder()
//                .addPath(new BezierLine(scorePose, fisrtLinePose))
//                .setNoDeceleration()
//                .setLinearHeadingInterpolation(scorePose.getHeading(), fisrtLinePose.getHeading())
//                .build();
//
//        pickupRow1 = follower.pathBuilder()
//                .addPath(new BezierLine(fisrtLinePose, pickup1Pose))
//                .setLinearHeadingInterpolation(fisrtLinePose.getHeading(), pickup1Pose.getHeading())
//                .build();
//
//        score1 = follower.pathBuilder()
//                .addPath(new BezierLine(pickup1Pose, scorePose))
//                .setLinearHeadingInterpolation(pickup1Pose.getHeading(), scorePose.getHeading())
//                .addParametricCallback(0.6, () -> configuration.intakeMotor.setPower(0))
////                .setTValueConstraint(0.9)
//                .build();
//
//        alignRow2 = follower.pathBuilder()
//                .addPath(new BezierLine(scorePose, secondLinePose))
//                .setLinearHeadingInterpolation(scorePose.getHeading(), secondLinePose.getHeading())
//                .build();
//
//        pickupRow2 = follower.pathBuilder()
//                .addPath(new BezierLine(secondLinePose, pickup2Pose))
//                .setLinearHeadingInterpolation(secondLinePose.getHeading(), pickup2Pose.getHeading())
//                .build();
//
//        openGate = follower.pathBuilder()
//                .addPath(new BezierCurve(pickup2Pose, new Pose(27, 62), openGatePose))
//                .setLinearHeadingInterpolation(pickup2Pose.getHeading(), openGatePose.getHeading())
//                .addParametricCallback(0.5, () -> configuration.intakeMotor.setPower(0.7))
//                .addParametricCallback(0.7, () -> follower.setMaxPower(0.6))
//                .build();
//
//        score2 = follower.pathBuilder()
//                .addPath(new BezierLine(openGatePose, scorePose))
//                .setLinearHeadingInterpolation(openGatePose.getHeading(), scorePose.getHeading())
//                .addParametricCallback(0.3, () -> configuration.intakeMotor.setPower(0))
////                .addParametricCallback(0.3, () -> launchSystem.adjustOffset(-2))
////                .setTValueConstraint(0.9)
//                .build();
//
//        alignRow3 = follower.pathBuilder()
//                .addPath(new BezierLine(scorePose, thirdLinePose))
//                .setLinearHeadingInterpolation(scorePose.getHeading(), thirdLinePose.getHeading())
//                .build();
//
//        pickupRow3 = follower.pathBuilder()
//                .addPath(new BezierLine(thirdLinePose, pickup3Pose))
//                .setLinearHeadingInterpolation(thirdLinePose.getHeading(), pickup3Pose.getHeading())
//                .build();
//
//        score3 = follower.pathBuilder()
//                .addPath(new BezierLine(pickup3Pose, scorePose))
//                .setLinearHeadingInterpolation(pickup3Pose.getHeading(), scorePose.getHeading())
//                .addParametricCallback(0, () -> configuration.intakeMotor.setPower(0.7))
//                .addParametricCallback(0.6, () -> configuration.intakeMotor.setPower(0))
////                .setTValueConstraint(0.9)
//                .build();
//
//
//        humanPickup =  follower.pathBuilder()
//                .addPath(new BezierCurve(scorePose, new Pose(4, 60), human))
//                .setConstantHeadingInterpolation(human.getHeading())
//                .addParametricCallback(0.5, () -> configuration.intakeMotor.setPower(1))
//                .addParametricCallback(0.8, () -> follower.setMaxPower(0.5))
////                .setTimeoutConstraint(500)
//
//                .addPath(new BezierLine(human, scorePose))
//                .setLinearHeadingInterpolation(human.getHeading(), scorePose.getHeading())
//                .addParametricCallback(0.67, () -> configuration.intakeMotor.setPower(0))
//                .addParametricCallback(0, () -> follower.setMaxPower(1))
//                .build();
//
//        park = follower.pathBuilder()
//                .addPath(new BezierLine(scorePose, parkPose))
//                .setLinearHeadingInterpolation(scorePose.getHeading(), parkPose.getHeading())
//                .build();
//
//
//    }
//
//    @Override
//    public void stop(){
//        Tele.startPose = follower.getPose();
//        LaunchSystem.lastSavedPosition = launchSystem.getCurrentDeg();
//        launchSystem.fullStop();
//    }
//}