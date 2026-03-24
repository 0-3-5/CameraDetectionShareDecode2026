package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static org.firstinspires.ftc.teamcode.agarthaauto.tuning.BrakeMecanumTuner.MECANUM_CONSTANTS;
import static org.firstinspires.ftc.teamcode.agarthaauto.tuning.BrakeMecanumTuner.PID_AXIS_PARAMS;
import static org.firstinspires.ftc.teamcode.agarthaauto.tuning.BrakeMecanumTuner.PID_H_PARAMS;
import static org.firstinspires.ftc.teamcode.agarthaauto.tuning.BrakeMecanumTuner.PRIORITY_PARAMS;
import static org.firstinspires.ftc.teamcode.util.constants.Constants.AIM_PARAMS;
import static org.firstinspires.ftc.teamcode.util.constants.Constants.AUTO_MOVEMENT_PARAMS;
import static org.firstinspires.ftc.teamcode.util.constants.Constants.CAMERA_PARAMS;
import static org.firstinspires.ftc.teamcode.util.constants.Constants.INTAKE_PARAMS;
import static org.firstinspires.ftc.teamcode.util.constants.Constants.RGB_PARAMS;
import static org.firstinspires.ftc.teamcode.util.constants.Constants.SENSOR_PARAMS;
import static org.firstinspires.ftc.teamcode.util.constants.Constants.SERVO_PARAMS;
import static org.firstinspires.ftc.teamcode.util.constants.Constants.TELEOP_MOVEMENT_PARAMS;
import static org.firstinspires.ftc.teamcode.util.constants.Constants.TRAJECTORIES;
import static org.firstinspires.ftc.teamcode.util.math.DistanceUtil.closestPointOnTriangle;
import static org.firstinspires.ftc.teamcode.util.math.DistanceUtil.computeRightTriangleAngles;
import static org.firstinspires.ftc.teamcode.util.math.DistanceUtil.distance;
import static org.firstinspires.ftc.teamcode.util.math.MirrorTrajectory.mirror;
import static org.firstinspires.ftc.teamcode.util.math.Shooter.getOptimalRPM;
import static org.firstinspires.ftc.teamcode.util.math.VectorUtil.rotateVector;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.actions.ComplexAction;
import org.firstinspires.ftc.teamcode.actions.SimpleAction;
import org.firstinspires.ftc.teamcode.actions.complexactions.IntakePID;
import org.firstinspires.ftc.teamcode.actions.complexactions.Score;
import org.firstinspires.ftc.teamcode.actions.complexactions.ShooterPID;
import org.firstinspires.ftc.teamcode.agarthaauto.Drive;
import org.firstinspires.ftc.teamcode.agarthaauto.structure.AdmissibleError;
import org.firstinspires.ftc.teamcode.agarthaauto.structure.AxisPriority;
import org.firstinspires.ftc.teamcode.agarthaauto.structure.Localizer;
import org.firstinspires.ftc.teamcode.agarthaauto.structure.MecanumConstants;
import org.firstinspires.ftc.teamcode.agarthaauto.structure.MecanumMotors;
import org.firstinspires.ftc.teamcode.agarthaauto.structure.NLPIDCoefficients;
import org.firstinspires.ftc.teamcode.agarthaauto.structure.Pose2D;
import org.firstinspires.ftc.teamcode.agarthaauto.structure.Waypoint;
import org.firstinspires.ftc.teamcode.agarthaauto.tuning.MainMecanumTuner;
import org.firstinspires.ftc.teamcode.init.HardwareInit;
import org.firstinspires.ftc.teamcode.util.posestorage.PoseStorage;
import org.firstinspires.ftc.teamcode.util.math.DistanceUtil;
import org.firstinspires.ftc.teamcode.util.pinpoint.PinpointManager;
import org.firstinspires.ftc.teamcode.util.sensors.ColorSensor;

@Autonomous
public class AutoFarRedLeaveMax extends LinearOpMode {

    int step = 0;

    public static int balls = 6;

    long lastActionTime = System.currentTimeMillis();

    boolean outtakeOn = false;

    Drive drive;

    long lastTime = System.currentTimeMillis();

    Limelight3A limelight;

    long lastTargeted = System.currentTimeMillis();
    long targetStartTime = System.currentTimeMillis();
    boolean targeting = false;

    boolean endgame = false;
    double yError = 0;
    private VoltageSensor voltageSensor;

    @Override
    public void runOpMode() throws InterruptedException {
        HardwareInit components = new HardwareInit();
        components.init(hardwareMap);

        this.voltageSensor = components.voltageSensor;

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(5);
        limelight.start();

        SimpleAction sm = new SimpleAction(components);
        sm.drop();

        MecanumMotors motors = new MecanumMotors(components.frontRight, components.frontLeft, components.rearRight, components.rearLeft);
        PinpointManager pinpoint = new PinpointManager(hardwareMap);
        Localizer localizer = new Localizer(pinpoint::getPoseEstimatePinpoint, pinpoint::update);
        NLPIDCoefficients coeffs_Axis = new NLPIDCoefficients(PID_AXIS_PARAMS.kP, PID_AXIS_PARAMS.kI, PID_AXIS_PARAMS.kD, PID_AXIS_PARAMS.kE, PID_AXIS_PARAMS.kC, PID_AXIS_PARAMS.kS, PID_AXIS_PARAMS.integralLimit, PID_AXIS_PARAMS.pExponent, PID_AXIS_PARAMS.dExponent);
        NLPIDCoefficients coeffs_H = new NLPIDCoefficients(PID_H_PARAMS.kP, PID_H_PARAMS.kI, PID_H_PARAMS.kD, PID_H_PARAMS.kE, PID_H_PARAMS.kC, PID_H_PARAMS.kS, PID_H_PARAMS.integralLimit, PID_H_PARAMS.pExponent, PID_H_PARAMS.dExponent);
        org.firstinspires.ftc.teamcode.agarthaauto.structure.MecanumConstants mecanumConstants = new org.firstinspires.ftc.teamcode.agarthaauto.structure.MecanumConstants(MECANUM_CONSTANTS.lookahead, MECANUM_CONSTANTS.maxMixedSlowdown, MECANUM_CONSTANTS.singleAxisSwitchDist, MECANUM_CONSTANTS.velocityCompensate, MECANUM_CONSTANTS.angleLookaheadCompensate, MECANUM_CONSTANTS.headingSlowdownStopDist, MECANUM_CONSTANTS.startHeadingPreference, MECANUM_CONSTANTS.minInverse, MECANUM_CONSTANTS.angleLookaheadMultiplier, MECANUM_CONSTANTS.eulerCurveMultiplier,  MECANUM_CONSTANTS.headingSlowdownStopDist2, MECANUM_CONSTANTS.headingSlowdownStopDistMult, MECANUM_CONSTANTS.headingSlowdownStopDist2Mult);
        org.firstinspires.ftc.teamcode.agarthaauto.Drive drive = new org.firstinspires.ftc.teamcode.agarthaauto.Drive(sm::brake, sm::drop, motors, mecanumConstants, coeffs_Axis, coeffs_H, localizer, new AxisPriority(PRIORITY_PARAMS.X, PRIORITY_PARAMS.Y, PRIORITY_PARAMS.H));


        ComplexAction cm = new ComplexAction(components);
        IntakePID intakePID = new IntakePID(components);

        double targetRPM = 0;

        PinpointManager.resetPinpoint();

        ShooterPID shooter = new ShooterPID(components);
        Score score = new Score(components, 0, 0);
        ColorSensor colorSensor = new ColorSensor(hardwareMap);

        sm.servoTransfer(SERVO_PARAMS.servoClose);

        double[] pythonOutput = {1};
        double targetX = -1;
        double targetY = -1;

        waitForStart();
        if (isStopRequested()) return;

        boolean wantToShoot = true;

        boolean first = false;

        double startTime = System.currentTimeMillis();

        double color = 0.5;

        while (opModeIsActive()) {
            cm.loop();
            sm.loop();
            drive.update();
            colorSensor.update(SENSOR_PARAMS.confirmTimer, SENSOR_PARAMS.forgetTimer);

            PoseStorage.lastX = drive.getCurrentX();
            PoseStorage.lastY = drive.getCurrentY();
            PoseStorage.lastH = drive.getCurrentH();
            PoseStorage.initialized = true;

            intakePID.action();
            shooter.action();
            score.action(shooter.getCurrentRPM());

            if (color >= RGB_PARAMS.maxColor) {
                RGB_PARAMS.colorStep = RGB_PARAMS.colorStep * -1;
            }

            if (color <= RGB_PARAMS.minColor) {
                RGB_PARAMS.colorStep = RGB_PARAMS.colorStep * -1;
            }

            color += RGB_PARAMS.colorStep;

            sm.led(color);

            double x1 = drive.getCurrentX(), y1 = drive.getCurrentY();

            double goalX = 365.76;
            double goalY = 365.76;
            double dist = distance(x1,y1,goalX,goalY);
            targetRPM = getOptimalRPM(dist, drive.getCurrentY());

            if (Math.abs(drive.getErrorH()) * 1.75 + Math.sqrt(drive.getErrorX() * drive.getErrorX() + drive.getErrorY() + drive.getErrorY()) < AUTO_MOVEMENT_PARAMS.outtakeOpenDist && wantToShoot || true) {
                outtakeOn = true;
            }

            if (!wantToShoot) {
                intakePID.setTargetRPM(INTAKE_PARAMS.intakeRPM);
                sm.drop();
            }
            if (Math.abs(Math.toDegrees(drive.getErrorH())) + Math.abs(drive.getErrorX()) + Math.abs(drive.getErrorY()) <= AUTO_MOVEMENT_PARAMS.servoOpenDist && wantToShoot) {
                sm.servoTransfer(SERVO_PARAMS.servoOpen);
            }else if (Math.abs(Math.toDegrees(drive.getErrorH())) + Math.abs(drive.getErrorX()) + Math.abs(drive.getErrorY()) <= AUTO_MOVEMENT_PARAMS.servoLoosenDist && wantToShoot) {
                sm.servoTransfer(SERVO_PARAMS.servoLoosen);
            }

            if (outtakeOn) {
                score.setMaxRPM(targetRPM + 350);
                score.setMinRPM(targetRPM - 350);
                shooter.setTargetRPM(targetRPM);
            } else {
                shooter.setTargetRPM(0);
            }

            long time = System.currentTimeMillis();


            double currentVoltage = 12.8;
            if (voltageSensor != null) {
                currentVoltage = voltageSensor.getVoltage();
            }
            
            //this auto shoots the preload, the 3rd spike then cycles from the human player zone to the far shooting zone using the camera

            switch (step) {
                case 0:
                    if (time - lastActionTime >= 0) {
                        score.setMoving(true);
                        pinpoint.setPose(new Pose2D(226.9566, 27.1030, -1.568));
                        wantToShoot = true;
                        drive.setTrajectory(TRAJECTORIES.shootFar);
                        sm.servoTransfer(SERVO_PARAMS.servoClose);
                        lastActionTime = time;
                        step++;
                    }
                    break;

                case 1:
                    if(!drive.isDriving()  && time - lastActionTime >= 100) {
                        if (!first) {
                            lastActionTime = time;
                            first = true;
                        }
                        intakePID.setTargetRPM(INTAKE_PARAMS.shootRPM);
                        if(time - lastActionTime >= AUTO_MOVEMENT_PARAMS.shootTime * (AUTO_MOVEMENT_PARAMS.nominalVoltage / currentVoltage)) {
                            wantToShoot = false;
                            score.setMoving(false);
                            outtakeOn = false;
                            colorSensor.set3Balls(false);
                            lastActionTime = time;
                            step++;
                        }
                    }
                    break;

                case 2:
                    if (true) {
                        score.setMoving(false);
                        intakePID.setTargetRPM(INTAKE_PARAMS.intakeRPM);
                        sm.servoTransfer(SERVO_PARAMS.servoClose);
                        drive.setTrajectory(TRAJECTORIES.balls3Far);
                        outtakeOn = false;
                        lastActionTime = time;
                        step++;

                    }
                    break;
                case 3:
                    if (!drive.isDriving()) {
                        //    sm.servoTransfer(SERVO_PARAMS.servoClose);
                        wantToShoot = true;
                        drive.setTrajectory(TRAJECTORIES.shootFar);
                        lastActionTime = time;
                        step++;

                    }
                    break;

                case 4:
                    if (time - lastActionTime >= AUTO_MOVEMENT_PARAMS.intakeExtraTime) {
                        intakePID.setTargetRPM(0);
                        lastActionTime = time;
                        step++;
                        first = true;

                    }
                    break;

                case 5:
                    if(!drive.isDriving()) {
                        if (first) {
                            lastActionTime = time;
                            first = false;
                        }
                        score.setMoving(true);
                        intakePID.setTargetRPM(INTAKE_PARAMS.shootRPM);
                        if(time - lastActionTime >= AUTO_MOVEMENT_PARAMS.shootTime * (AUTO_MOVEMENT_PARAMS.nominalVoltage / currentVoltage)) {
                            wantToShoot = false;
                            score.setMoving(false);
                            outtakeOn = false;
                            colorSensor.set3Balls(false);
                            lastActionTime = time;
                            step++;
                        }
                    }
                    break;

                case 6:
                    // reset point for the cycle loop
                    if (!drive.isDriving() || time - lastActionTime >= 1500) {
                        drive.setTrajectory(TRAJECTORIES.cameraTrajectoryFar);
                        lastActionTime = time;
                        step = 100;
                        score.setMoving(false);
                        lastTargeted = System.currentTimeMillis();
                        targetStartTime = System.currentTimeMillis();

                    }
                    break;

                case 100:

                    // sorry for the spaghetti code most of this was done right before comp, here is the bulk of the camera code


                    // wait 100 ms so the path follower has time to turn around and prevent the camera from seeing outside the field, not really necessary if the python algorithm is properly calibrated
                    if(time - lastActionTime >= 100) {
                        limelight.pipelineSwitch(5);

                        // back off when close to wall, go to the stationary position for looking for artefacts when none are visible
                        if (drive.getCurrentX() >= 365.76 - (7.17 * 4.74) && !colorSensor.has3Balls()) {
                            drive.setTrajectory(TRAJECTORIES.cameraTrajectoryFar);
                        }


                        if (!colorSensor.has3Balls()) {
                            drive.resetTrajectory();
                            sm.servoTransfer(SERVO_PARAMS.servoClose);
                            LLResult result = limelight.getLatestResult();

                            // avoid null pointer exception if the camera doesn't work
                            if (result != null) {
                                pythonOutput = result.getPythonOutput();

                                if (pythonOutput != null && pythonOutput.length > 6) {
                                    targetX = pythonOutput[1];
                                }
                            }

                            // get ready to intake by turning the intake on
                            intakePID.setTargetRPM(INTAKE_PARAMS.intakeRPM);
                            sm.servoTransfer(SERVO_PARAMS.servoClose);

                            // entering the if only if it deteccts an artefact (pythonOutput[0] == 1)
                            if (targetX != -1 && pythonOutput[0] == 1 && pythonOutput != null) {
                                if (!targeting) {
                                    targetStartTime = System.currentTimeMillis();
                                }
                                targeting = true;
                                lastTargeted = System.currentTimeMillis();
                                double distancePx = pythonOutput[6];

                                // p controller for strafing, the setpoint being the ideal column

//                                public double kP_Strafe = 0.0135;
//
//                                public double kP_Turn = 0.00004;
//
//                                public double maxStrafe = 1;
//
//                                public double maxTurn = 1;
//
//                                public double waitTime = 1000;
//
//                                public double kForwardSpeed = 0.01;
//                                public double minForwardSpeed = 0.7;
//                                public double maxForwardSpeed = 1;

                                // these are the values we use

                                double strafePower = distancePx * CAMERA_PARAMS.kP_Strafe;
                                if (strafePower >= CAMERA_PARAMS.maxStrafe) {
                                    strafePower = CAMERA_PARAMS.maxStrafe;
                                }
                                if (strafePower <= -CAMERA_PARAMS.maxStrafe) {
                                    strafePower = -CAMERA_PARAMS.maxStrafe;
                                }

                                // p controller for turn also, helps a little if the robot also rotates

                                double turnPower = distancePx * CAMERA_PARAMS.kP_Turn;
                                if (turnPower >= CAMERA_PARAMS.maxTurn) {
                                    turnPower = CAMERA_PARAMS.maxTurn;
                                }
                                if (turnPower <= -CAMERA_PARAMS.maxTurn) {
                                    turnPower = -CAMERA_PARAMS.maxTurn;
                                }
                                double pointY = 239 - pythonOutput[2];

                                yError = pointY;

                                // forward power is being adjusted based on how close the nearest artefact is
                                double forwardPower = clamp(CAMERA_PARAMS.kForwardSpeed * pointY, CAMERA_PARAMS.minForwardSpeed, CAMERA_PARAMS.maxForwardSpeed);

                                applyPowers(motors, forwardPower + strafePower + turnPower, forwardPower - strafePower - turnPower, forwardPower - strafePower + turnPower, forwardPower + strafePower - turnPower);
                            } else {
                                // if not seeing any artefacts with the camera go the the predefined position where it has the best visibility over the human player zone
                                targeting = false;
                                if (drive.getTrajectory() == null)
                                    drive.setTrajectory(TRAJECTORIES.cameraTrajectoryFar);
                            }
                        }


                        // these are the end conditions that make the robot go shoot, these varied a lot troughout the season, right now it wants to score right after it detected 2 balls
                        // or after a timeout
                        if (System.currentTimeMillis() - lastTargeted >= 1000 && colorSensor.has2Balls()) {
                            lastActionTime = time;
                            step++;
                        }


                        if (colorSensor.has3Balls() || time - targetStartTime >= 2200) {
                            lastActionTime = time;
                            step++;
                        }
                    }
                    break;

                case 101:
                    if (true || time - lastActionTime >= 2000) {
                        intakePID.setTargetRPM(0);
                        wantToShoot = true;
                        drive.setTrajectory(TRAJECTORIES.shootFar);
                        lastActionTime = time;
                        step++;

                    }
                    break;

                case 102:
                    if (time - lastActionTime >= AUTO_MOVEMENT_PARAMS.intakeExtraTime) {
                        intakePID.setTargetRPM(0);
                        lastActionTime = time;
                        step++;
                        first = true;

                    }
                    break;

                case 103:
                    if(!drive.isDriving()) {
                        if (first) {
                            lastActionTime = time;
                            first = false;
                        }
                        score.setMoving(true);
                        intakePID.setTargetRPM(INTAKE_PARAMS.shootRPM);
                        if(time - lastActionTime >= AUTO_MOVEMENT_PARAMS.shootTime * (AUTO_MOVEMENT_PARAMS.nominalVoltage / currentVoltage)) {
                            wantToShoot = false;
                            score.setMoving(false);
                            outtakeOn = false;
                            colorSensor.set3Balls(false);
                            lastActionTime = time;
                            // reset the cycle loop after shooting the balls
                            step = 6;
                            balls += 3;
                        }
                    }
                    break;

            }

            // when close to the end of the auto period make sure the robot scores
            if (time - startTime >= 26500 && !endgame) {
                step = 101;
                endgame = true;
                lastActionTime = time;
                intakePID.setTargetRPM(0);

            }

            // make sure the robot leaves the shooting zone at the end of auto
            if (time - startTime >= 29200) {
                step = 67;
                intakePID.setTargetRPM(0);
                outtakeOn = false;
                wantToShoot = false;
                drive.setTrajectory(TRAJECTORIES.leaveFar);
            }

            // if looking at the human player zone for too long shift heading towards the gate to see rolling artefacts earlier

            if (System.currentTimeMillis() - lastTargeted >= 1000) {
                TRAJECTORIES.cameraTrajectoryFar = new Waypoint[]{new Waypoint(new Pose2D(230.02, 41.33 - 7.5, 0.3394), 0, new AdmissibleError(8.5, 8.5, Math.toRadians(8.5)), true)};
            } else {
                TRAJECTORIES.cameraTrajectoryFar = new Waypoint[]{new Waypoint(new Pose2D(230.02, 41.33 - 7.5, -0.0394), 0, new AdmissibleError(8.5, 8.5, Math.toRadians(8.5)), true)};
            }



            telemetry.addData("Balls", balls);
            telemetry.addData("Step", step);
            telemetry.addData("Dt", time - lastTime);
            lastTime = time;
            telemetry.addData("Waypoint", drive.getWaypoint());
            telemetry.addData("Robot X", "%.2f", drive.getCurrentX());
            telemetry.addData("Robot Y", "%.2f", drive.getCurrentY());
            telemetry.addData("Heading", "%.2f", Math.toDegrees(drive.getCurrentH()));

            telemetry.addData("Target X", "%.2f", drive.getTargetX());
            telemetry.addData("Target Y", "%.2f", drive.getTargetY());
            telemetry.addData("Target Heading", "%.2f", Math.toDegrees(drive.getTargetH()));

            telemetry.addData("Error X", "%.2f", drive.getErrorX());
            telemetry.addData("Error Y", "%.2f", drive.getErrorY());
            telemetry.addData("Error Heading", "%.2f", Math.toDegrees(drive.getErrorH()));

            telemetry.addData("Waypoint", drive.getWaypoint());
            telemetry.addData("Driving", drive.isDriving());

            telemetry.update();

        }

    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private void applyPowers(MecanumMotors m, double fl, double fr, double rl, double rr) {
        m.frontLeft.setPower(fl);
        m.frontRight.setPower(fr);
        m.rearLeft.setPower(rl);
        m.rearRight.setPower(rr);
    }
}
