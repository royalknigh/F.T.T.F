package org.firstinspires.ftc.teamcode.configs;

//import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.pedropathing.geometry.Pose;

import org.firstinspires.ftc.teamcode.comp.tele.TeleBioRed;

@Configurable
public class LaunchSystem {
    // Separate the physical motor from the data port
    private final DcMotorEx lm1, lm2, im, turretMotor, turretEncoderPort;
    private final Servo stopper, marco;

    private ElapsedTime launchTimer = new ElapsedTime();
    private ElapsedTime turretTimer = new ElapsedTime();

    public static double currentTargetVelocity, idleVelocity = 1500;

    // PERSISTENCE: Saved from Auto.stop()
    public static double lastSavedPosition = 0;

    public static double holdBall = 0.37, middleBall = 0.69, passBall = 0.5;
    //0.37, 0.62 -> Decode Values
    // --- PID Constants ---
    public static double turretP = 0.017;
    public static double turretI = 0.005;
    public static double turretD = 0.00003;
    private double lastError = 0;
    private double integralSum = 0;
    private final double kS = 0.07;

    public static double P = 25.33;
    public static double F = 13.12151153;

    public boolean ok=false;


    // --- Gearing Logic (REV Through-Bore 8192 TPR | 190/30 Ratio) ---
    private final double TICKS_PER_DEGREE = (8192.0 * (154.0 / 38.0)) / 360.0;

    public static double turretOffsetDeg = 0;
    public double turretOffsetDegPurple = 0;
    private boolean trackingEnabled = false;
    private boolean isResetting = false;
    private boolean isLaunching = false;
    private boolean resetTimer = true;

    private boolean speedReached = false;

    public static double recoilMult=0.004;

    public static double BALL_HORIZONTAL_SPEED_IPS = 200;

    private double estimateFlightTime(double distance) {
        return distance / BALL_HORIZONTAL_SPEED_IPS;
    }
    // DECODE
    public static final Pose blueGoalPose = new Pose(0, 144);
    public static final Pose redGoalPose = new Pose(144, 144);
    public static final Pose redpurpleGoalPose = new Pose(75,(-139)); // First Robotics Initiative - FRI Cybermoon
    public static final Pose redpurpleGoalPoseAuto = new Pose(82,4); // First Robotics Initiative - FRI Cybermoon
    public static final Pose bluepurpleGoalPose = new Pose(70,(-131)); // First Robotics Initiative - FRI Cybermoon
    public static final Pose bluePurpleGoalPoseAuto = new Pose(64,4); // First Robotics Initiative - FRI Cybermoon
    private Pose goalPose = blueGoalPose;

    //BIOBUZZ
    public static final Pose redHiveUp = new Pose(59, 58);
    public static final Pose redHiveUpAuto = new Pose(59, 58);
    public static final Pose redHiveDownAuto = new Pose(62, 84);
    public static final Pose redHiveDown = new Pose(62.5, 85);
    public static final Pose blueHiveUp = new Pose(85, 85);
    public static final Pose blueHiveDown = new Pose(85, 58);
    public static final Pose blueHiveDownAuto = new Pose(79, 61);




    public LaunchSystem(Configuration config, Pose pose) {
        this.lm1 = config.launchMotor1;
        this.lm2 = config.launchMotor2;
        this.im = config.intakeMotor;
        this.stopper = config.stopper;
        this.marco = config.marco;
        this.goalPose = pose;

//        if(lm1==null) throw new RuntimeException("lm1!!!");
//        if(lm2==null) throw new RuntimeException("lm2!!!");
        // CRITICAL: Decouple Power and Data
        this.turretMotor = config.turretMotor;
        this.turretEncoderPort = config.frontLeftMotor; // Encoder is here

        // Setup Flywheels
        lm1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lm2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lm1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        lm2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Setup Turret Data Port
//        if (!isTeleop) {
        turretEncoderPort.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
//        }
        turretEncoderPort.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Setup Turret Motor
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Load the handoff position
//        this.turretOffsetDeg = lastSavedPosition;

        updatePIDF();
    }

    public void setGoalPose(Pose goalPose) {
        this.goalPose = goalPose;
    }

    public void updateTurret(Pose robotPose, double robotVelX, double robotVelY, boolean blue) {
        double currentDeg = getCurrentDeg(blue);
        double targetDeg;

        if (trackingEnabled) {
            double distance = returnDistance(robotPose);
            double flightTime = estimateFlightTime(distance);

            // Predict where the robot will BE when ball arrives
            double futureX = robotPose.getX() + robotVelX * flightTime;
            double futureY = robotPose.getY() + robotVelY * flightTime;


            double dx = goalPose.getX() - futureX;
            double dy = goalPose.getY() - futureY;
            double fieldAngle = Math.toDegrees(Math.atan2(dy, dx));
            double robotHeading = Math.toDegrees(robotPose.getHeading());


            double rawTarget = betterNormalize(fieldAngle - robotHeading);

            if (rawTarget > 210) {
                targetDeg = 210;//250
            } else if (rawTarget < -170) {
                targetDeg = -170;//-110
            } else {
                targetDeg = rawTarget;
            }
        } else {
            targetDeg = isResetting ? 0 : currentDeg;
        }
        double error = targetDeg - currentDeg;

        // PID Math
        double dt = turretTimer.seconds();
        if (dt <= 0) dt = 0.001;
        turretTimer.reset();

        if (trackingEnabled || isResetting) {
            integralSum += error * dt;
            // Anti-windup pentru a proteja motorul la margini
            integralSum = Range.clip(integralSum, -20, 20);
        } else {
            integralSum = 0;
        }

        double derivative = (error - lastError) / dt;
        lastError = error;

        double power = (error * turretP) + (integralSum * turretI) + (derivative * turretD);

        // Static friction compensation (kS)
        if (Math.abs(error) > 1.0) power += Math.signum(error) * kS;

        // Deadzone pentru stabilitate
        if (Math.abs(error) < 0.5) power = 0;

        // Limităm puterea pentru a nu brusca mecanismul la capete
        turretMotor.setPower(Range.clip(power, -1, 1));
    }

    public void updateTurret(Pose robotPose, double robotVelX, double robotVelY) {
        double currentDeg = getCurrentDeg();
        double targetDeg;

        if (trackingEnabled) {
            double distance = returnDistance(robotPose);
            double flightTime = estimateFlightTime(distance);

            // Predict where the robot will BE when ball arrives
            double futureX = robotPose.getX() + robotVelX * flightTime;
            double futureY = robotPose.getY() + robotVelY * flightTime;


            double dx = goalPose.getX() - futureX;
            double dy = goalPose.getY() - futureY;
            double fieldAngle = Math.toDegrees(Math.atan2(dy, dx));
            double robotHeading = Math.toDegrees(robotPose.getHeading());

            double rawTarget = betterNormalize(fieldAngle - robotHeading);

            if (rawTarget > 210) {
                targetDeg = 210;//250
            } else if (rawTarget < -170) {
                targetDeg = -170;//-110
            } else {
                targetDeg = rawTarget;
            }
        } else {
            targetDeg = isResetting ? 0 : currentDeg;
        }
        double error = targetDeg - currentDeg;

        // PID Math
        double dt = turretTimer.seconds();
        if (dt <= 0) dt = 0.001;
        turretTimer.reset();

        if (trackingEnabled || isResetting) {
            integralSum += error * dt;
            // Anti-windup pentru a proteja motorul la margini
            integralSum = Range.clip(integralSum, -20, 20);
        } else {
            integralSum = 0;
        }

        double derivative = (error - lastError) / dt;
        lastError = error;

        double power = (error * turretP) + (integralSum * turretI) + (derivative * turretD);

        // Static friction compensation (kS)
        if (Math.abs(error) > 1.0) power += Math.signum(error) * kS;

        // Deadzone pentru stabilitate
        if (Math.abs(error) < 0.5) power = 0;

        // Limităm puterea pentru a nu brusca mecanismul la capete
        turretMotor.setPower(Range.clip(power, -1, 1));
    }

    private double betterNormalize(double degrees) {
        while (degrees > 200) //230 -> 170
            degrees -= 360;
        while (degrees < -170) //-130 -> -190
            degrees += 360;
        return degrees;
    }

    public double getCurrentDeg() {
        return -(turretEncoderPort.getCurrentPosition() / TICKS_PER_DEGREE) + turretOffsetDeg;
    }

    public double getCurrentDeg(boolean blue) {
        if(blue)
            return -(turretEncoderPort.getCurrentPosition() / TICKS_PER_DEGREE) + turretOffsetDeg;
        else
            return -(turretEncoderPort.getCurrentPosition() / TICKS_PER_DEGREE) + turretOffsetDegPurple;
    }

    public void manualZeroTurret() {
        turretEncoderPort.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretEncoderPort.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretOffsetDeg = 0;
        turretOffsetDegPurple = 0;
        lastSavedPosition = 0;
    }

    public void toggleTracking() { trackingEnabled = !trackingEnabled; isResetting = false; }
    public void startReset() { isResetting = true; trackingEnabled = false; }
    public boolean isTracking() { return trackingEnabled; }

    public void start(double target) {
        this.isLaunching = true;
        this.resetTimer = true;
    }
    public void idle() {
        if (isLaunching) return;
        isLaunching = false;
        stopper.setPosition(holdBall);
        im.setPower(0);

        lm1.setVelocity(idleVelocity);
//        lm2.setVelocity(idleVelocity);
    }

    public boolean update(double distance, double currentDynamicSpeed) {
        updatePIDF();
        if (!isLaunching) return true;
        lm1.setVelocity(currentDynamicSpeed);
//        lm2.setVelocity(currentDynamicSpeed);
        this.currentTargetVelocity = currentDynamicSpeed;

        if (!speedReached && getVelocity() >= currentTargetVelocity - velocityDifference) {
            speedReached = true;
            launchTimer.reset();
            ok=true;
        }

        if (speedReached) {
            // Gradually decrease angle over time to compensate for velocity drop
            double recoilCompensation = 0;
            if (distance < 120) {
                recoilCompensation = launchTimer.seconds() * recoilMult; // grows over time
            }
            marco.setPosition(Range.clip(marco.getPosition() + recoilCompensation, 0.2, 0.55));
            if (launchTimer.milliseconds() > 50) {     //was 100x
//                if (getVelocity() >= currentTargetVelocity - 90) {
                    stopper.setPosition(passBall);
                    if (distance <= 90) {
                        im.setPower(0.75);
                        recoilMult = 0.003;
                    }
                    if (distance <= 120 && distance > 90) {
                        im.setPower(0.5);
                        recoilMult = 0.018;
                    } else if (distance < 120) {
                        im.setPower(0.75);
                        recoilMult = 0.003;
                    }
//                } else{
//                    im.setPower(0);
//                    stopper.setPosition(holdBall);
//                }
            }

            if (distance <= 120) {
                if (launchTimer.milliseconds() > 900) {
                    isLaunching = false;
                    speedReached = false;
                    resetTimer = true;
                    stopper.setPosition(holdBall);
                    im.setPower(0);
                    idle();
                    return true;
                }
            } else {
                if (getVelocity() >= currentTargetVelocity - velocityDifference) {
                    im.setPower(0.6);
                    stopper.setPosition(passBall);
                } else {
                    im.setPower(0);
                    stopper.setPosition(holdBall);
                    launchTimer.reset();
                }

                if (launchTimer.milliseconds() > 400) {     //was 500
                    isLaunching = false;
                    speedReached = false;
                    resetTimer = true;
                    stopper.setPosition(holdBall);
                    im.setPower(0);
                    idle();
                    return true;
                }
            }
        }

        return false;
    }
    public static double velocityDifference = 70;//was 60
    public void fullStop() { isLaunching = false; lm1.setVelocity(0);}
    public double getVelocity() { return (lm1.getVelocity()); }
    public double getVelocity1() { return lm1.getVelocity(); }
    public double getVelocity2() { return lm2.getVelocity(); }

    public double returnDistance(Pose robotPose){
        return Math.hypot(goalPose.getX() - robotPose.getX(), goalPose.getY() - robotPose.getY());
    }
    public void adjustOffset(double delta) { turretOffsetDeg += delta; }

    public void adjustOffset(double delta, boolean blue) {
        if(blue)
            turretOffsetDeg += delta;
        else turretOffsetDegPurple += delta;
    }
    public void updatePIDF() {
        lm1.setVelocityPIDFCoefficients(P, 0, 0, F);
//        lm2.setVelocityPIDFCoefficients(P, 0, 0, F);
    }
    public boolean isLaunching(){
        return isLaunching;
    }
    public double getTargetDeg(Pose robotPose) {
        double dx = goalPose.getX() - robotPose.getX();
        double dy = goalPose.getY() - robotPose.getY();
        double angleToGoalDeg = Math.toDegrees(Math.atan2(dy, dx));
        double robotHeadingDeg = Math.toDegrees(robotPose.getHeading());
        return (angleToGoalDeg - robotHeadingDeg) + turretOffsetDeg;

    }
    public double getTargetDeg(Pose robotPose, boolean blue) {
        double dx = goalPose.getX() - robotPose.getX();
        double dy = goalPose.getY() - robotPose.getY();
        double angleToGoalDeg = Math.toDegrees(Math.atan2(dy, dx));
        double robotHeadingDeg = Math.toDegrees(robotPose.getHeading());
        if(blue)
            return (angleToGoalDeg - robotHeadingDeg) + turretOffsetDeg;
        else
            return (angleToGoalDeg - robotHeadingDeg) + turretOffsetDegPurple;
    }
}