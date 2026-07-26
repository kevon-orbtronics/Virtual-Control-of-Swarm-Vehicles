package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.MotorControlAlgorithm;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
// Import LynxModule for Bulk Caching optimizations
import com.qualcomm.hardware.lynx.LynxModule;

import java.util.List;

@TeleOp(name = "KCBUS Master", group = "Linear OpMode")
public class Master_Bus extends LinearOpMode {
    
    // ----------------------------------------------------------------------- 
    // BUS Objects 
    // -----------------------------------------------------------------------
    private DigitalChannel clock;
    private DigitalChannel outputState;
    private DigitalChannel dataOut0;
    private DigitalChannel dataOut1;
    
    private DigitalChannel inputState;
    private DigitalChannel dataIn0;
    private DigitalChannel dataIn1;
    
    private ElapsedTime runtime = new ElapsedTime();
    
    // ======== BOT METRICS ===========
    private double ENCODER_TICKS_TO_FEET = 0.0022580;
    private double RADS_TO_NORM          = 1.0 / Math.PI;
    private double FRONTLEFTSERVOOFFSET  = 0.5728;
    private double FRONTRIGHTSERVOOFFSET = 0.36;
    private double BACKLEFTSERVOOFFSET   = 1.0 - 0.64;
    private double BACKRIGHTSERVOOFFSET  = 1.0 - 0.4496;
    private double YAWPRONEPOS1          = 1.0;
    private double PITCHPRONEPOS1        = 0.2;
    private double PITCHPRONEPOS2        = 0.55;
    private double PITCHPRONEPOS3        = 0.0;
    private double YAWPRONEPOS2           = 0.0;
    
    private double yawpos1          = 1.0;
    private double pitchpos1        = 0.2;
    private double pitchpos2        = 0.55;
    private double pitchpos3        = 0.0;
    private double yawpos2           = 0.0;
    
    private double prevyawpos1          = 1.0;
    private double prevpitchpos1        = 0.2;
    private double prevpitchpos2        = 0.55;
    private double prevpitchpos3        = 0.0;
    private double prevyawpos2          = 0.0;
    
    // Current clock state
    private boolean clockState = false;
    
    // State variables for Write function
    private boolean writeOffState = true;
    private int bitsWritten = 0;
    private int dataToWrite = 0;
    private int numberOfBits = 16;
    private int x = 0;
    
    // --- OPTIMIZATION: State variables to prevent redundant writes to outputs ---
    private boolean lastOut0State = false;
    private boolean lastOut1State = false;
    private boolean lastOutputStatePin = false;

    // --- OPTIMIZATION: Hardware Caching for Motors/Servos ---
    private double lastLeftEdgeVelocity = -10000.0;
    private double lastRightEdgeVelocity = -10000.0;
    private double lastLeftVelocity = -10000.0;
    private double lastRightVelocity = -10000.0;
    
    private double lastLeftAngle = -1000.0;
    private double lastRightAngle = -1000.0;

    // --- OPTIMIZATION: Replaced ArrayList with a fast primitive Circular Buffer ---
    private int[] dataBuffer = new int[5];
    private int bufferIndex = 0; 
    
    private int currentData = 0;
    private int numBitsRead = 0;
    private boolean prevInputState = false;
    private boolean newDataReady = false; // Triggers mainLoop only when needed
    
    // MOTORS AND ACTUATORS (Switched to DcMotorEx for Velocity control)
    private DcMotorEx leftFront;
    private DcMotorEx rightFront;
    private DcMotorEx leftMiddle;
    private DcMotorEx rightMiddle;
    private DcMotorEx leftBack;
    private DcMotorEx rightBack;
    
    private double speed          = 0;// in feet per second
    private double angleRate      = 0; // 1/r
    private int    armState       = 0;
    private int    prevArmState   = 0;
    private double tween          = 0.0f;
    
    // ======= Servos ==========
    private Servo leftFrontServo;
    private Servo rightFrontServo;
    private Servo leftBackServo;
    private Servo rightBackServo;
    private Servo yaw1;
    private Servo pitch1;
    private Servo pitch2;
    private Servo pitch3;
    private Servo yaw2;
    
    
    
    @Override 
    public void runOpMode() {
        
        // --- OPTIMIZATION: Enable Manual Bulk Caching ---
        // This drops read times from ~3ms per pin to ~1ms for the ENTIRE loop.
        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // --- Map hardware --------------------------------------------------- 
        clock       = hardwareMap.get(DigitalChannel.class, "clock");
        
        inputState  = hardwareMap.get(DigitalChannel.class, "input_state");
        dataIn0     = hardwareMap.get(DigitalChannel.class, "data_in_0");
        dataIn1     = hardwareMap.get(DigitalChannel.class, "data_in_1");
        
        // --- Configure directions ------------------------------------------- 
        clock.setMode(DigitalChannel.Mode.OUTPUT);
        
        inputState.setMode(DigitalChannel.Mode.INPUT);
        dataIn0.setMode(DigitalChannel.Mode.INPUT);
        dataIn1.setMode(DigitalChannel.Mode.INPUT);
        PIDFCoefficients myPidfCoefficients;
        
        // --- Idle state -----------------------------------------------------
        clock.setState(false);
        
        // ACTUATOR MAPPINGS (Using DcMotorEx)
        leftFront   = hardwareMap.get(DcMotorEx.class, "leftFront");
        rightFront  = hardwareMap.get(DcMotorEx.class, "rightFront");
        leftMiddle  = hardwareMap.get(DcMotorEx.class, "leftMiddle");
        rightMiddle = hardwareMap.get(DcMotorEx.class, "rightMiddle");    
        leftBack    = hardwareMap.get(DcMotorEx.class, "leftBack");
        rightBack   = hardwareMap.get(DcMotorEx.class, "rightBack");
        
        leftFrontServo  = hardwareMap.get(Servo.class, "leftFrontServo");
        rightFrontServo = hardwareMap.get(Servo.class, "rightFrontServo");
        leftBackServo   = hardwareMap.get(Servo.class, "leftBackServo");
        rightBackServo  = hardwareMap.get(Servo.class, "rightBackServo");
        yaw1            = hardwareMap.get(Servo.class, "Yaw1");
        yaw2            = hardwareMap.get(Servo.class, "Yaw2");
        pitch1          = hardwareMap.get(Servo.class, "Pitch1");
        pitch2          = hardwareMap.get(Servo.class, "Pitch2");
        pitch3          = hardwareMap.get(Servo.class, "Pitch3");
        
        telemetry.addLine("Initialized and Ready.");
        telemetry.update();
        
        waitForStart();
        myPidfCoefficients = new PIDFCoefficients(10, 3, 0, 7, MotorControlAlgorithm.PIDF);
        runtime.reset();
        
        if (opModeIsActive()) {
            setupMotors();
            setupServos(0.0f, 1.0f);
        }

        // ----------------------------------------------------------------------- 
        // Main loop 
        // -----------------------------------------------------------------------
        while (opModeIsActive()) {
            
            // --- OPTIMIZATION: Clear the hardware cache once per loop ---
            for (LynxModule hub : allHubs) {
                hub.clearBulkCache();
            }

            clockState = !clockState;
            
            if (clockState) {
                manageDataRead();
                updateTween();
                animateArm();
                updateArmParams();
            } 
            
            // Drive the physical clock line
            clock.setState(clockState);
        
            
            // --- OPTIMIZATION: Only parse calculations and actuators when NEW data arrives ---
            if (newDataReady) {
                mainLoop();
                telemetry.update();
                newDataReady = false;
            }
        } 
        
        // Clean up on stop. 
        clock.setState(false);
    } 
    
    // ----------------------------------------------------------------------- 
    // Bus helpers 
    // ----------------------------------------------------------------------- 
    
    private int readBits() {
        int bits = 0;
        if (dataIn0.getState()) { bits |= 0b01; }
        if (dataIn1.getState()) { bits |= 0b10; }
        return bits;
    } 
    

    private void manageDataRead() {
        boolean currentInputState = inputState.getState();
        
        // Falling Edge: Pi just finished sending data.
        if (!currentInputState && prevInputState) {
            if (currentData < 0 || currentData > 767) {
                currentData = 0;
            }
            
            // Push to primitive circular buffer array
            dataBuffer[bufferIndex] = currentData;
            bufferIndex = (bufferIndex + 1) % 5;
            
            // Flag that we have new data to process
            newDataReady = true;

            numBitsRead = 0;
            currentData = 0;
        } 
        // Active State: Pi is actively sending data.
        else if (currentInputState) {
            currentData = (currentData << 2) | readBits(); 
            numBitsRead += 2;
        }
        
        prevInputState = currentInputState;
    }
    
    private int getData(boolean latest) {
        // Retrieve from circular buffer
        if (latest) {
            return dataBuffer[(bufferIndex + 4) % 5]; // Most recently written
        }
        return dataBuffer[bufferIndex]; // Oldest
    }
    
    private void setupMotors() {
        leftFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftMiddle.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightMiddle.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        
        leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftMiddle.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightMiddle.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftMiddle.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
    }
    
    private void setupServos(float min, float max) {
        // Reverse Directions of the back servos
        leftBackServo.setDirection(Servo.Direction.REVERSE);
        rightBackServo.setDirection(Servo.Direction.REVERSE);
        
        // Set the ranges for the servos
        leftFrontServo.scaleRange(min, max);
        rightFrontServo.scaleRange(min, max);
        leftBackServo.scaleRange(min, max);
        rightBackServo.scaleRange(min, max);
        yaw1.scaleRange(min, max);
        yaw2.scaleRange(min, max);
        pitch1.scaleRange(min, max);
        pitch2.scaleRange(min, max);
        pitch2.scaleRange(min, max);
        
        // Set the servo positions
        leftFrontServo.setPosition(FRONTLEFTSERVOOFFSET);
        leftBackServo.setPosition(BACKLEFTSERVOOFFSET);
        rightFrontServo.setPosition(FRONTRIGHTSERVOOFFSET);
        rightBackServo.setPosition(BACKRIGHTSERVOOFFSET);
        yaw1.setPosition(YAWPRONEPOS1);
        pitch1.setPosition(PITCHPRONEPOS1);
        pitch2.setPosition(PITCHPRONEPOS2);
        pitch3.setPosition(PITCHPRONEPOS3);
        yaw2.setPosition(YAWPRONEPOS2);
    }
    
    private void updateArmParams() {
        if (armState != prevArmState) {
            // A new arm state has come in so update set tween back to 0
            tween = 0.0f;
            telemetry.addLine("Tween back to 0");
            telemetry.update();
        }
        switch (armState) {
            case 0:
                {
                    yawpos1    = YAWPRONEPOS1;
                    pitchpos1  = PITCHPRONEPOS1;
                    pitchpos2  = PITCHPRONEPOS2;
                    pitchpos3  = PITCHPRONEPOS3;
                    yawpos2    = YAWPRONEPOS2;
                    telemetry.addLine("Case 0 Active");
                    telemetry.update();
                    break;
                }
            case 1:
                {
                    yawpos1    = YAWPRONEPOS1;
                    pitchpos1  = PITCHPRONEPOS1;
                    pitchpos2  = PITCHPRONEPOS2;
                    pitchpos3  = PITCHPRONEPOS3;
                    yawpos2    = 0.5;
                    telemetry.addLine("Case 1 Active");
                    telemetry.update();
                    break;
                }
            case 2:
                {
                    yawpos1    = 1.0 - YAWPRONEPOS1;
                    pitchpos1  = PITCHPRONEPOS1;
                    pitchpos2  = PITCHPRONEPOS2;
                    pitchpos3  = PITCHPRONEPOS3;
                    yawpos2    = 0.5;
                    telemetry.addLine("Case 2 Active");
                    telemetry.update();
                    break;
                }
            case 3:
                {
                    yawpos1    = YAWPRONEPOS1;
                    pitchpos1  = PITCHPRONEPOS1 + 0.5;
                    pitchpos2  = PITCHPRONEPOS2 + 0.5;
                    pitchpos3  = PITCHPRONEPOS3;
                    yawpos2    = 0.5;
                    telemetry.addLine("Case 3 Active");
                    telemetry.update();
                    break;
                }
            case 4:
                {
                    yawpos1    = 1.0 - YAWPRONEPOS1;
                    pitchpos1  = PITCHPRONEPOS1 + 0.5;
                    pitchpos2  = PITCHPRONEPOS2 + 0.5;
                    pitchpos3  = PITCHPRONEPOS3;
                    yawpos2    = 0.5;
                    telemetry.addLine("Case 4 Active");
                    telemetry.update();
                    break;
                }
            default:
                {
                    yawpos1    = YAWPRONEPOS1;
                    pitchpos1  = PITCHPRONEPOS1;
                    pitchpos2  = PITCHPRONEPOS2;
                    pitchpos3  = PITCHPRONEPOS3;
                    yawpos2    = YAWPRONEPOS2;
                    telemetry.addLine("Default Case Active");
                    telemetry.update();
                    break;
                }
        }
    }
    
    private void updateTween() {
        if (tween == 1.0) {
            // When the animation is done the tween is 1.0 in that case you can
            // set the previos positions to the current so the next arm update
            // will have the past arm position values.
            prevyawpos1      = yawpos1;
            prevpitchpos1    = pitchpos1;
            prevpitchpos2    = pitchpos2;
            prevpitchpos3    = pitchpos3;
            prevyawpos2      = yawpos2;
            prevArmState = armState;
            armState += 1; // Each time it is done go to another arm position.
            return;
        }
        tween += 0.0025;
        if (tween > 1.0f) {
            tween = 1.0f;
        }
    }
    
    private void animateArm() {
        // Linear transition between states.
        yaw1.setPosition(tween * yawpos1 + (1 - tween) * prevyawpos1);
        pitch1.setPosition(tween * pitchpos1 + (1 - tween) * prevpitchpos1);
        pitch2.setPosition(tween * pitchpos2 + (1 - tween) * prevpitchpos2);
        pitch3.setPosition(tween * pitchpos3 + (1 - tween) * prevpitchpos3);
        yaw2.setPosition(tween * yawpos2 + (1 - tween) * prevyawpos2);
    }
    
    private void mainLoop() {
        int latestData = getData(true);
        if (latestData < 128) {
            speed = latestData * 20 * ENCODER_TICKS_TO_FEET; // in feet per second
        } else if (latestData < 256) {
            angleRate = (latestData - 192) * Math.PI / 180.0; // convert to rads
        } else if (latestData < 384) {
            //armState = latestData - 256;
        }
        
        // Calculate Velocities based on speed and angle rate
        double omega = speed * angleRate;
        double targetLeftVelocity; // in ticks per second
        double targetRightVelocity;
        double targetLeftEdgeVelocity;
        double targetRightEdgeVelocity;
        double radius;
        double leftAngle;
        double rightAngle;
        
        
        if (Math.abs(omega) > 0) {
            radius = 1 / angleRate; // in feet and center radius of bot
            double leftWheelRadius = radius - 0.609554;
            double rightWheelRadius = radius + 0.609554;
            double sign = omega > 0? 1.0: -1.0;
            double leftEdgeWheelRadius = Math.sqrt((radius - 0.3937) * (radius - 0.3937) + 0.69992);
            double rightEdgeWheelRadius = Math.sqrt((radius + 0.3937) * (radius + 0.3937) + 0.69992);
            targetLeftVelocity  = omega * leftWheelRadius / ENCODER_TICKS_TO_FEET;
            targetRightVelocity = omega * rightWheelRadius / ENCODER_TICKS_TO_FEET;
            targetLeftEdgeVelocity = omega * sign * leftEdgeWheelRadius / ENCODER_TICKS_TO_FEET;
            targetRightEdgeVelocity = omega * sign * rightEdgeWheelRadius / ENCODER_TICKS_TO_FEET;
            leftAngle = Math.atan(0.836614 / leftEdgeWheelRadius * sign) * RADS_TO_NORM;
            rightAngle = Math.atan(0.836614 / rightEdgeWheelRadius * sign) * RADS_TO_NORM;
        } else {
            targetLeftVelocity  = speed / ENCODER_TICKS_TO_FEET;
            targetRightVelocity = speed / ENCODER_TICKS_TO_FEET;
            targetLeftEdgeVelocity = speed / ENCODER_TICKS_TO_FEET;
            targetRightEdgeVelocity = speed  / ENCODER_TICKS_TO_FEET;
            leftAngle = 0;
            rightAngle = 0;
            telemetry.addData("Current Position: ", leftMiddle.getCurrentPosition());
        }

        // --- UPDATE FRONT AND BACK MOTORS (Edge Speeds) ---
        if (Math.abs(targetLeftEdgeVelocity - lastLeftEdgeVelocity) > 0.005) {
            leftFront.setVelocity(targetLeftEdgeVelocity);
            leftBack.setVelocity(targetLeftEdgeVelocity);
            lastLeftEdgeVelocity = targetLeftEdgeVelocity;
            
        }
        
        if (Math.abs(targetRightEdgeVelocity - lastRightEdgeVelocity) > 0.005) {
            rightFront.setVelocity(targetRightEdgeVelocity);
            rightBack.setVelocity(targetRightEdgeVelocity);
            lastRightEdgeVelocity = targetRightEdgeVelocity;
        }

        // --- UPDATE MIDDLE MOTORS (Standard Speeds) ---
        if (Math.abs(targetLeftVelocity - lastLeftVelocity) > 0.005) {
            leftMiddle.setVelocity(targetLeftVelocity);
            lastLeftVelocity = targetLeftVelocity;
        }

        if (Math.abs(targetRightVelocity - lastRightVelocity) > 0.005) {
            rightMiddle.setVelocity(targetRightVelocity);
            lastRightVelocity = targetRightVelocity;
        }

        // --- UPDATE SERVOS ---
        if (Math.abs(leftAngle - lastLeftAngle) > 0.005) {
            leftFrontServo.setPosition(leftAngle + FRONTLEFTSERVOOFFSET);
            leftBackServo.setPosition(leftAngle + BACKLEFTSERVOOFFSET);
            lastLeftAngle = leftAngle;
        }

        if (Math.abs(rightAngle - lastRightAngle) > 0.005) {
            rightFrontServo.setPosition(rightAngle + FRONTRIGHTSERVOOFFSET);
            rightBackServo.setPosition(rightAngle + BACKRIGHTSERVOOFFSET);
            lastRightAngle = rightAngle;
        }
    }
}
