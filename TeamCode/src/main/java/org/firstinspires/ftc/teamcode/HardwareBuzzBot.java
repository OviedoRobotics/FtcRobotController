package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;

import static com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection;
import static com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection;
import static java.lang.Thread.sleep;

import java.util.List;
import java.util.concurrent.TimeUnit;

/*
 * Hardware class for 2026-2027 BIOBUZZ season
 */
public class HardwareBuzzBot
{
    //====== REV CONTROL/EXPANSION HUBS =====
    LynxModule controlHub;
    LynxModule expansionHub;
	
	// Battery voltage monitoring (since shooter is brutal on batteries)
    public  double controlHubV        = 0.0;
    long    controlHubVLastUpdateTime = 0;
    boolean batteryLevelMonitoring    = false; // PRACTICE ONLY! DISABLE FOR COMPETITION! (slow I2C reads!)
    boolean ledBatteryWarningOverride = false; // lock out other LED pattern updates.
    private static final double LOW_BATTERY_THRESHOLD = 10.5;
    
    //====== INERTIAL MEASUREMENT UNIT (IMU) =====
    protected IMU imu          = null;
    public double headingAngle = 0.0;
    public double tiltAngle    = 0.0;

    //====== GOBILDA PINPOINT ODOMETRY COMPUTER ======
    GoBildaPinpointDriver odom;

    //====== LIMELIGHT SMART CAMERA ======
    public  Limelight3A limelight;

    // Configure this limelight slot for AprilTag 36h11, IDs 30-45, with corner output enabled
    public final int    APRILTAG_PIPELINE = 0;
                                                      // RED AUDIENCE-SIDE HIVE:
    public int          redAudienceVisible   = 0;     // - Count of AprilTags 30-33 visible
    public int          redAudienceScorable  = 0;     // - Count of AprilTags in correct pose
    public boolean      redAudienceUp        = false; // - Flag indicating hive is up and scorable
                                                      // RED SCORING-SIDE HIVE:
    public int          redScoringVisible    = 0;     // - Count of AprilTags 34-37 visible
    public int          redScoringScorable   = 0;     // - Count of AprilTags in correct pose
    public boolean      redScoringUp         = false; // - Flag indicating hive is up and scorable
                                                      // BLUE AUDIENCE-SIDE HIVE:
    public int          blueAudienceVisible  = 0;     // - Count of AprilTags 38-41 visible
    public int          blueAudienceScorable = 0;     // - Count of AprilTags in correct pose
    public boolean      blueAudienceUp       = false; // - Flag indicating hive is up and scorable
                                                      // BLUE SCORING-SIDE HIVE:
    public int          blueScoringVisible   = 0;     // - Count of AprilTags 42-45 visible
    public int          blueScoringScorable  = 0;     // - Count of AprilTags in correct pose
    public boolean      blueScoringUp        = false; // - Flag indicating hive is up and scorable
    
    // NOTE: strictly speaking only the four boolean variables need to be defined here; the other
    // counters could have local scope within limelightHiveStatusUpdate().  We made them public
    // so we can display them in our telemetry for debugging purposes.    

    //====== MECANUM DRIVETRAIN MOTORS (RUN_USING_ENCODER) =====
    protected DcMotorEx frontLeftMotor     = null;
    public int          frontLeftMotorTgt  = 0;       // RUN_TO_POSITION target encoder count
    public int          frontLeftMotorPos  = 0;       // current encoder count
    public double       frontLeftMotorVel  = 0.0;     // encoder counts per second
    public double       frontLeftMotorAmps = 0.0;     // current power draw (Amps)

    protected DcMotorEx frontRightMotor    = null;
    public int          frontRightMotorTgt = 0;       // RUN_TO_POSITION target encoder count
    public int          frontRightMotorPos = 0;       // current encoder count
    public double       frontRightMotorVel = 0.0;     // encoder counts per second
    public double       frontRightMotorAmps= 0.0;     // current power draw (Amps)

    protected DcMotorEx rearLeftMotor      = null;
    public int          rearLeftMotorTgt   = 0;       // RUN_TO_POSITION target encoder count
    public int          rearLeftMotorPos   = 0;       // current encoder count
    public double       rearLeftMotorVel   = 0.0;     // encoder counts per second
    public double       rearLeftMotorAmps  = 0.0;     // current power draw (Amps)

    protected DcMotorEx rearRightMotor     = null;
    public int          rearRightMotorTgt  = 0;       // RUN_TO_POSITION target encoder count
    public int          rearRightMotorPos  = 0;       // current encoder count
    public double       rearRightMotorVel  = 0.0;     // encoder counts per second
    public double       rearRightMotorAmps = 0.0;     // current power draw (Amps)

    public final static double MIN_DRIVE_POW      = 0.03;    // Minimum speed to move the robot
    public final static double MIN_TURN_POW       = 0.03;    // Minimum speed to turn the robot
    public final static double MIN_STRAFE_POW     = 0.04;    // Minimum speed to strafe the robot
    protected double COUNTS_PER_MOTOR_REV  = 28.0;    // goBilda Yellow Jacket Planetary Gear Motor Encoders
    // TODO: update COUNTS/REV for SwyftDrive motors!!
    protected double DRIVE_GEAR_REDUCTION  = 12.7;    // SwyftDrive 12.7:1 (475rpm) gear ratio
    protected double MECANUM_SLIPPAGE      = 1.01;    // one wheel revolution doesn't achieve 6" x 3.1415 of travel.
    protected double WHEEL_DIAMETER_INCHES = 3.38583; // (86mm) -- for computing circumference
    protected double COUNTS_PER_INCH       = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION * MECANUM_SLIPPAGE) / (WHEEL_DIAMETER_INCHES * 3.1415);
    // The math above assumes motor encoders.  For REV odometry pods, the counts per inch is different
    protected double COUNTS_PER_INCH2      = 1738.4;  // 8192 counts-per-rev / (1.5" omni wheel * PI)

    // Absolute Position of Robot on the field.
    double robotGlobalXCoordinatePosition       = 0;   // inches
    double robotGlobalYCoordinatePosition       = 0;   // inches
    double robotOrientationDegrees              = 0;   // degrees

    double robotGlobalXvelocity                 = 0;   // inches/sec
    double robotGlobalYvelocity                 = 0;   // inches/sec
    double robotAngleVelocity                   = 0;   // degrees/sec

    //====== 2026 BIOBUZZ SEASON MECHANISM MOTORS (RUN_USING_ENCODER) =====
    protected DcMotorEx intakeMotor     = null;
    protected DcMotorEx transportMotor  = null;//

    public final static double INTAKE_FWD_COLLECT = +0.90;  // aggressively collect
    public final static double INTAKE_FWD_PRELOAD = +0.25;  // SLOWLY collect
    public final static double INTAKE_REV_REJECT  = -0.60;  // gently reject overcollect so don't send flying
    public final static double INTAKE_AUTO_REJECT = -0.95;  // make extra sure we reject overcollect in auto

    public final static double TRANSPORT_SHOOT   = +0.50;   // aggressively transport while shooting
    public final static double TRANSPORT_COLLECT = +0.20;   // gently transport while collecting
    public final static double TRANSPORT_REV     = -0.40;   // gently reject overcollect so don't send flying

    protected DcMotorEx shooterMotorP   = null;  // upper
    protected DcMotorEx shooterMotorN   = null;  // lower
    public    Boolean   shooterMotorPon = false;
    public    Boolean   shooterMotorNon = false;
    public    double    shooterMotorPVel = 0.0;  // encoder counts per second
    public    double    shooterMotorNVel = 0.0;  // encoder counts per second
    public    double    shooterTargetVel = 0.0;  // encoder counts per second
    public    double    shooterMotorPAmps= 0.0;  // mA
    public    double    shooterMotorNAmps= 0.0;  // mA

    protected DcMotorEx injectorMotorP  = null;

    public    Servo     flowerServo = null;
    public    Boolean   flowerServoUp = false;

    public final static double FLOWER_SERVO_BAR_INIT = 0.56;
    public final static double FLOWER_SERVO_BAR_UP = 0.98;
    public final static double FLOWER_SERVO_BAR_DOWN = 0.56;

    public    double      shooterMotorsSet   = 0.0;
    public    boolean     shooterMotorsReady = false; // Have we reached the target velocity?
    public    ElapsedTime shooterMotorsTimer = new ElapsedTime();
    public    double      shooterMotorsTime  = 0.0;   // how long it took to reach "ready" (msec)

    // Time [sec] from the moment the shoot button is pressed until ball leaves the flywheel.
    // (measured using high-frame-rate cellphone video)
    private static final double TSHOOT_SECONDS = 0.25;  

    // 3 iterations is more than enough for convergence (runs in microseconds)
    private static final int VELOCITY_COMPENSATION_ITERATIONS = 3;

    //====== TURRET SERVOS (Axon MAX with gearbox) =====
    public Servo       turretPservo = null;
    public Servo       turretNservo = null;

    public AnalogInput turretPanalogV = null;
    public AnalogInput turretNanalogV = null;

    //----- POLLEN TURRET SERVO VARIABLES -----
    public double      turretPservoSet     = 0.0;   // Axon servo commanded setpoint (0..1)
    public double      turretPservoGet     = 0.0;   // Axon servo queried setpoint (0..1)
    public double      turretPservoCur     = 0.0;   // Axon servo current position (0..1)
    public double      turretPservoAng     = 0.0;   // Axon servo current angle (degrees)
    public double      turretPanglelOffset = 0.0;   // for when auto-aim gets off (before we recalibrate)
    public boolean     turretPservoBusy    = false; // Are we  moving toward a new angle?
    public boolean     turretPinPos        = false; // Have we achieved the new angle (within tolerance)
    public boolean     turretPrangeLimited = false; // Are we unable to achieve the angle autoaim wants?

    //----- NECTAR TURRET SERVO VARIABLES -----
    public double      turretNservoSet     = 0.0;   // Axon servo commanded setpoint (0..1)
    public double      turretNservoGet     = 0.0;   // Axon servo queried setpoint (0..1)
    public double      turretNservoCur     = 0.0;   // Axon servo current position (0..1)
    public double      turretNservoAng     = 0.0;   // Axon servo current angle (degrees)
    public double      turretNanglelOffset = 0.0;   // for when auto-aim gets off (before we recalibrate)
    public boolean     turretNservoBusy    = false; // Are we  moving toward a new angle?
    public boolean     turretNinPos        = false; // Have we achieved the new angle (within tolerance)
    public boolean     turretNrangeLimited = false; // Are we unable to achieve the angle autoaim wants?

    // NOTE: Although the turret can spin +/-180deg, we may want to limit to less due to cable management
    public final static double TURRETP_SERVO_MAXH     = 0.972;    // HARDWARE MAXIMUM
    public final static double TURRETP_SERVO_MAXH_DEG = +180.00; 
    public final static double TURRETP_SERVO_MAXU     = 0.730;    // USER MAXIMUM
    public final static double TURRETP_SERVO_MAXU_DEG = +90.00;
    public final static double TURRETP_SERVO_INIT     = 0.495;    // centered at 0 deg
    public final static double TURRETP_SERVO_OFFSET   = -0.000;   // if 0.500 isn't perfectly straight forward
    public final static double TURRETP_SERVO_MINU     = 0.257;    // USER MINIMUM
    public final static double TURRETP_SERVO_MINU_DEG = -90.00;
    public final static double TURRETP_SERVO_MINH     = 0.013;    // HARDWARE MINIMUM
    public final static double TURRETP_SERVO_MINH_DEG = -180.00;

    public final static double TURRETN_SERVO_MAXH     = 1.000;    // HARDWARE MAXIMUM
    public final static double TURRETN_SERVO_MAXH_DEG = +180.00; 
    public final static double TURRETN_SERVO_MAXU     = 0.779;    // USER MAXIMUM
    public final static double TURRETN_SERVO_MAXU_DEG = +90.00; 
    public final static double TURRETN_SERVO_INIT     = 0.500;    // centered at 0 deg
    public final static double TURRETN_SERVO_OFFSET   = 0.000;    // if 0.500 isn't perfectly straight forward
    public final static double TURRETN_SERVO_MINU     = 0.221;    // USER MINIMUM
    public final static double TURRETN_SERVO_MINU_DEG = -90.00;
    public final static double TURRETN_SERVO_MINH     = 0.000;    // HARDWARE MINIMUM
    public final static double TURRETN_SERVO_MINH_DEG = -180.00;

    // Axon MAX servo:  0..1 = 350 degrees
    // Axon Overdrive: 3.2:1 (48-tooth servo gear driving a 15-tooth pinion gear) = 1120 degrees
    // goBilda Turret: 2.75:1 (64-tooth servo gear driving a 176-tooth turret) = 407.27 degrees
//  public double TURRET_CTS_PER_DEG = 0.0024553571428571; // 1.0/407.27
    public double TURRET_CTS_PER_DEG = 0.0026638888888889;

    //====== goBilda Prism LED CONTROLLER (controlled via I2C cable) =====
/*
    GoBildaPrismDriver prism = null;
    // Create individual objects (called Animations) for each LED using SOLID pattern (no blink/animation)
    // and populate with default/starting colors
    //    LED 0 = Spinventory LEFT   contents (white=empty; purple/green=ball)
    //    LED 1 = Spinventory CENTER contents (white=empty; purple/green
    //    LED 2 = Spinventory RIGHT  contents (white=empty; purple/green=ball)
    //    LEDs 3-5 = Shoot Status (yellow=not-ready; blue=ready)
    PrismAnimations.Solid ledLeftBall   = new PrismAnimations.Solid(Color.WHITE,10,  0, 0);
    PrismAnimations.Solid ledCenterBall = new PrismAnimations.Solid(Color.WHITE,10,  1, 1);
    PrismAnimations.Solid ledRightBall  = new PrismAnimations.Solid(Color.WHITE,10,  2, 2);
    PrismAnimations.Solid ledShootReady = new PrismAnimations.Solid(Color.RED,  30,  3, 5);
    PrismAnimations.Solid ledLowBattery = new PrismAnimations.Solid(Color.ORANGE,  100,  0, 5);
    public boolean        shootReadyPrev = false;  // Track changes in ShootReady status so
    public boolean        shootReadyNow  = false;  // we know when to update the LED colors
    public boolean        goodFieldPosition = false; // Are we too close to shoot into the hive?
*/
    /* local OpMode members. */
    protected HardwareMap hwMap = null;
    private final ElapsedTime period  = new ElapsedTime();

    /* Constructor */
    public HardwareBuzzBot(){
    }

    /* Initialize standard Hardware interfaces */
    public void init(HardwareMap ahwMap, boolean isAutonomous ) throws InterruptedException {
        // Save reference to Hardware map
        hwMap = ahwMap;

        // Configure REV control/expansion hubs for bulk reads (faster!)
        for (LynxModule module : hwMap.getAll(LynxModule.class)) {
            if(module.isParent()) {
                controlHub = module;
            } else {
                expansionHub = module;
            }
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Initialize REV Control Hub IMU
        // NOTE: call this first so it defines whether we're ROBOT1 or ROBOT2
        initIMU( isAutonomous );

        //--------------------------------------------------------------------------------------------
        // Locate the odometry controller in our hardware settings
        odom = hwMap.get(GoBildaPinpointDriver.class,"odom");  // Expansion Hub I2C port 1
        odom.setOffsets(-68.22, -164.44, DistanceUnit.MM);     // odometry pod x,y offsets relative center of robot
        odom.setEncoderResolution( GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD ); // 4bar pods
        odom.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                                  GoBildaPinpointDriver.EncoderDirection.REVERSED);
        if( isAutonomous ) {
            odom.resetPosAndIMU();
        }

        //--------------------------------------------------------------------------------------------
        // Locate the limelight3a camera in our hardware settings
        // NOTE: Control Hub is assigned eth0 address 172.29.0.1 by limelight DHCP server
        limelight = hwMap.get(Limelight3A.class, "limelight");

        //--------------------------------------------------------------------------------------------
        // Define and Initialize drivetrain motors
        frontLeftMotor  = hwMap.get(DcMotorEx.class,"FrontLeft");  // Control Hub port 0 (FORWARD)
        frontRightMotor = hwMap.get(DcMotorEx.class,"FrontRight"); // Expansion Hub port 2 (reverse)
        rearLeftMotor   = hwMap.get(DcMotorEx.class,"RearLeft");   // Control Hub port 1 (FORWARD)
        rearRightMotor  = hwMap.get(DcMotorEx.class,"RearRight");  // Expansion Hub port 3 (reverse)

        frontLeftMotor.setDirection(DcMotor.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotor.Direction.REVERSE);
        rearLeftMotor.setDirection(DcMotor.Direction.FORWARD);
        rearRightMotor.setDirection(DcMotor.Direction.REVERSE);

        // Set all drivetrain motors to zero power
        driveTrainMotorsZero();

        // Set all drivetrain motors to run WITH encoders.
        frontLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rearLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rearRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rearLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rearRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        //Set all drivetrain motors to brake when at zero power
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rearLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rearRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        //--------------------------------------------------------------------------------------------
        // Define and Initialize intake motor
        intakeMotor = hwMap.get(DcMotorEx.class,"IntakeMotor"); // Expansion Hub port 1 (reverse)
        intakeMotor.setDirection( DcMotor.Direction.REVERSE );
        intakeMotor.setPower( 0.0 );
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Define and Initialize transporter motor
        transportMotor = hwMap.get(DcMotorEx.class,"Transport"); // ControlHub port 3 (reverse)
        transportMotor.setDirection( DcMotor.Direction.REVERSE );
        transportMotor.setPower( 0.0 );
        transportMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        transportMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transportMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Define and Initialize transporter motor
        injectorMotorP = hwMap.get(DcMotorEx.class,"injectorMotorP"); // ControlHub port 2 (reverse)
        injectorMotorP.setDirection( DcMotor.Direction.FORWARD );
        injectorMotorP.setPower( 0.0 );
        injectorMotorP.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        injectorMotorP.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        injectorMotorP.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        //--------------------------------------------------------------------------------------------
        // Define and Initialize the two 6000rpm shooter motors
        // NOTE ON SPEED CONTROL:
        // - RUN_WITHOUT_ENCODER is open-loop control where setPower() directly sets voltage
        //   (proportional to raw speed). This ignores encoder data for regulation, so speed
        //   varies with load and/or battery voltage level.
        // - RUN_USING_ENCODER is closed-loop velocity control using a built-in PID loop.
        //   Here, setPower() requests a velocity (in encoder ticks per second, scaled by
        //   max speed), and the motor controller adjusts power to maintain it. The encoder
        //   provides consistent speed under varying conditions.

        // NOTE ON PIDF CONTROL:  The PID coefficients (11/12/26) were tuned using the calibration program. 
        // Proportional (P) is increased to 200+ as a result of the large shooter mass.
        // The feed-forward value of 13 is used to maintain speed control under
        // load (meaning when the ball enters the shooter and slows down the flywheel)

        shooterMotorP = hwMap.get(DcMotorEx.class,"pollenMotor");  // Expansion Hub port 0
        shooterMotorP.setDirection(DcMotor.Direction.FORWARD);
        shooterMotorP.setPower( 0.0 );
        shooterMotorP.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotorP.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotorP.setZeroPowerBehavior( DcMotor.ZeroPowerBehavior.FLOAT);
        PIDFCoefficients pollenPIDF = new PIDFCoefficients( 220, 0, 0, 12.8 );
        shooterMotorP.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pollenPIDF);
/*
        shooterMotorN = hwMap.get(DcMotorEx.class,"nectarMotor"); // Control Hub port 3
        shooterMotorN.setDirection(DcMotor.Direction.FORWARD);
        shooterMotorN.setPower( 0.0 );
        shooterMotorN.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotorN.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotorN.setZeroPowerBehavior( DcMotor.ZeroPowerBehavior.FLOAT);
        PIDFCoefficients nectarPIDF = new PIDFCoefficients( 220, 0, 0, 12.8 );
        shooterMotorN.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, nectarPIDF);
*/
        //--------------------------------------------------------------------------------------------
        // Initialize the servos that rotate the turrets
        // 0 = turretPservo
        // 1 =
        // 2 = turretNservo
        // 3 =
        turretPservo = hwMap.servo.get("turretPservo");                    // servo port 0 (Control Hub)
        turretNservo = hwMap.servo.get("turretNservo");                    // servo port 2 (Control Hub)
        turretPanalogV = hwMap.tryGet(AnalogInput.class, "turretPanalogV");
        turretNanalogV = hwMap.tryGet(AnalogInput.class, "turretNanalogV");

        //--------------------------------------------------------------------------------------------
        // Initialize the servos that inject the balls
        flowerServo = hwMap.servo.get("flowerServo");         // servo port 5 Control Hub
        flowerServoUp = false;

        // Ensure all servos are in the initialize position (YES for auto; NO for teleop)
        if( isAutonomous ) {
           resetEncoders();
        }

    } /* init */

    /*--------------------------------------------------------------------------------------------*/
    // Resets odometry starting position and angle to the specified starting orientation
    // Needed to either start at zero for Teleop if we haven't run Autonomous first, or to
    // transfer any offset from autonomous to teleop if the frame of reference differs.
    public void resetGlobalCoordinatePosition( double posX, double posY, double posAngleDegree ){
//      robot.odom.resetPosAndIMU();   // don't need full recalibration; just reset our position in case of any movement
        setPinpointFieldPosition( posX, posY); // in case we don't run autonomous first!
        odom.setHeading(posAngleDegree, AngleUnit.DEGREES);
        robotGlobalXCoordinatePosition = posX;  // This will get overwritten the first time
        robotGlobalYCoordinatePosition = posY;  // we call robot.odom.update()!
        robotOrientationDegrees        = posAngleDegree;
    } // resetGlobalCoordinatePosition

    /*--------------------------------------------------------------------------------------------*/
    public void resetEncoders() throws InterruptedException {
        // initialize/calibrate the pinpoint odometry computer
        odom.resetPosAndIMU();
        imu.resetYaw();
        turretPservoSetPosition( TURRETP_SERVO_INIT );
        turretNservoSetPosition( TURRETN_SERVO_INIT );
        flowerServo.setPosition(FLOWER_SERVO_BAR_INIT );
    } // resetEncoders

    /*--------------------------------------------------------------------------------------------*/
    public void initIMU( boolean isAutonomous )
    {
        // Determine if we're running on ROBOT1 (7592-C) or ROBOT2 (7592-D) based on IMU name
        // (we use tryGet() instead of the standard get() to avoid an exception when not found)
        imu = hwMap.tryGet(IMU.class, "imu");   // control hub I2C port 1
        // Define and initialize REV Expansion Hub IMU (common for both ROBOT1 and ROBOT2)
        LogoFacingDirection logoDirection = LogoFacingDirection.RIGHT;
        UsbFacingDirection  usbDirection  = UsbFacingDirection.FORWARD;
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(logoDirection, usbDirection);
        imu.initialize(new IMU.Parameters(orientationOnRobot));
        if( isAutonomous ) {
            imu.resetYaw();
        }
    } // initIMU()

    /*--------------------------------------------------------------------------------------------*/
    public double headingIMU()
    {
        Orientation angles = imu.getRobotOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.DEGREES);
        headingAngle = angles.firstAngle;
        tiltAngle = angles.secondAngle;
        return -headingAngle;  // degrees (+90 is CW; -90 is CCW)
    } // headingIMU

    /*--------------------------------------------------------------------------------------------*/
    public void readBulkData() {
        // For MANUAL mode, we must clear the BulkCache once per control cycle
        expansionHub.clearBulkCache();
        controlHub.clearBulkCache();

        // Is this during driver practice, where we need to monitor battery health every 5 sec?
        if( batteryLevelMonitoring ) {
            long currentNanoTime = System.nanoTime();
            long elapsedNanoTime = currentNanoTime - controlHubVLastUpdateTime;
            boolean timeForNewBatteryReading = (elapsedNanoTime > TimeUnit.SECONDS.toNanos(5));
            // Must wait until shooter is OFF to get a true battery voltage level reading
            if( timeForNewBatteryReading && !shooterMotorPon) {
                // Update our control hub voltage information
                controlHubV = controlHub.getInputVoltage(VoltageUnit.VOLTS);
                controlHubVLastUpdateTime = currentNanoTime;
            } // time to check
        } // are we monitoring

        // Get a fresh set of values for this cycle
        //   getCurrentPosition() / getTargetPosition() / getTargetPositionTolerance()
        //   getPower() / getVelocity() / getCurrent()
        shooterMotorPVel = shooterMotorP.getVelocity();
//      shooterMotorNVel = shooterMotorN.getVelocity();
        boolean shooterMotorPReady = (Math.abs(shooterMotorPVel - shooterTargetVel) < 25)? true:false;
//      boolean shooterMotorNReady = (Math.abs(shooterMotorNVel - shooterTargetVel) < 25)? true:false;
        shooterMotorsReady = shooterMotorPReady;
        if( shooterMotorsReady && (shooterMotorsTime == 0) ) {
            shooterMotorsTime = shooterMotorsTimer.milliseconds();
        }
        // NOTE: motor mA data is NOT part of the bulk-read, so increases cycle time!
//      shooterMotorPAmps = shooterMotorP.getCurrent(MILLIAMPS);
//      shooterMotorNAmps = shooterMotorP.getCurrent(MILLIAMPS);

        // Where have our turrets been commanded to?
        turretPservoGet = turretPservo.getPosition();
        turretNservoGet = turretNservo.getPosition();

        // Where is the turret currently located?
        turretPservoCur = computeAxonPos( turretPanalogV.getVoltage() );
        turretPservoAng = computeAxonAngle( turretPservoCur, TURRETP_SERVO_INIT, TURRET_CTS_PER_DEG );

        turretNservoCur = computeAxonPos( turretNanalogV.getVoltage() );
        turretNservoAng = computeAxonAngle( turretNservoCur, TURRETN_SERVO_INIT, TURRET_CTS_PER_DEG );

        // Are we winthing tolerance of the desired position?
        turretPinPos = (Math.abs(turretPservoCur - turretPservoSet) < 0.006);
        if(turretPservoBusy && turretPinPos ) {
            turretPservoBusy = false;
        }
        turretNinPos = (Math.abs(turretNservoCur - turretNservoSet) < 0.006);
        if(turretNservoBusy && turretNinPos ) {
            turretNservoBusy = false;
        }
    } // readBulkData

    /*--------------------------------------------------------------------------------------------*/
    public void shooterMotorsSetPower( double shooterPower )
    {
        shooterMotorP.setPower( shooterPower );
//      shooterMotorN.setPower( shooterPower );
        shooterMotorsSet = shooterPower;
        shooterTargetVel = computeShooterVelocity(shooterPower);
        // reset our "ready" flag and start a timer
        shooterMotorPon = (shooterPower > 0.40)? true:false;
        shooterMotorsReady = false;
        shooterMotorsTime = 0.0;  // lets us only capture time ONCE, when shooter reaches ready
        shooterMotorsTimer.reset();
    } // shooterMotorsSetPower

    /*--------------------------------------------------------------------------------------------*/
    public void shooterMotorsSetVelocity( double shooterVelocity )
    {
        shooterMotorP.setVelocity( shooterVelocity );
        // New target? reset our "ready" flag and restart the timer (auto-aim calls this every loop)
        if( shooterVelocity != shooterTargetVel ) {
            shooterTargetVel   = shooterVelocity;
            shooterMotorsReady = false;
            shooterMotorsTime  = 0.0;
            shooterMotorsTimer.reset();
        }
    } // shooterMotorsSetVelocity

    /*--------------------------------------------------------------------------------------------*/
    public void injectorMotorP( double injectorPower )
    {
        injectorMotorP.setPower( injectorPower );
    } // shooterMotorsSetVelocity

    /*--------------------------------------------------------------------------------------------*/
    public void limelightPipelineSwitch( int pipeline_number )
    {
        limelight.pipelineSwitch( pipeline_number );
    } // limelightPipelineSwitch

    /*--------------------------------------------------------------------------------------------*/
    public void limelightStart()
    {
        // Start polling for data (skipping this has getLatestResult() return null results)
        limelight.start();
    } // limelightStart

    /*--------------------------------------------------------------------------------------------*/
    public void limelightStop()
    {
        // Start polling for data (skipping this has getLatestResult() return null results)
        limelight.stop();
    } // limelightStop

    /*--------------------------------------------------------------------------------------------*/
    public void limelightHiveStatusUpdate()
    {
        // Reset all our counters.  If all AprilTags drop out of view, resetting ensures we don't
        // operate off stale data.  We must re-detect AprilTags every cycle to maintain "scorable".
        redAudienceVisible  = 0;  redAudienceScorable  = 0;  redAudienceUp  = false;
        redScoringVisible   = 0;  redScoringScorable   = 0;  redScoringUp   = false;
        blueAudienceVisible = 0;  blueAudienceScorable = 0;  blueAudienceUp = false;
        blueScoringVisible  = 0;  blueScoringScorable  = 0;  blueScoringUp  = false;

        // Get a new set of data from the limelight
        LLResult llResult = limelight.getLatestResult();
        if( llResult == null ) return;
        
        // Categorize the AprilTags detected into:
        // A) CLUSTER GROUP: 30-33=redAudience; 34-37=redScoring; 38-41=blueAudience;  42-45=blueScoring 
        // B) SCORABLE: Is each AprilTag detected in that cluster "scorable" (ftcPose.roll between -90 to +90)?

        List<LLResultTypes.FiducialResult> fiducialResults = llResult.getFiducialResults();
        for (LLResultTypes.FiducialResult fr : fiducialResults) {
            // Ignore AprilTags that aren't associated with the red/blue hives
            int id = fr.getFiducialId();
            if( (id < 30) || (id > 45) ) continue;
            // We know that if the roll angle of the AprilTag is between -90deg and +90deg than
            // we're seeing it "rightside up" and that hive cell is scorable.  Alternatively, if
            // the ftcPose.roll value is outside that range then the AprilTag is upside down and
            // we're detecting that hive cell from the opposite side (upside down and not scorable).
            double rollAngle = fr.getTargetPoseCameraSpace().getOrientation().getRoll();
            boolean rightSideUp = ((rollAngle >= -90) && (rollAngle <= +90));
            // Assign to the appropriate AprilTag cluster.  The visible count is another indication
            // of whether the hive cell is scorable.  When the cell is tipped down, the AprilTags on
            // the bottom of the cell can be obscured by the top of the hive base.
            switch( id ) {
                case 34: case 35: case 36: case 37:
                   redAudienceVisible++;
                   redAudienceScorable += (rightSideUp)? 1:0;
                   break;
                case 30: case 31: case 32: case 33:
                   redScoringVisible++;
                   redScoringScorable += (rightSideUp)? 1:0;
                   break;
                case 38: case 39: case 40: case 41:
                   blueAudienceVisible++;
                   blueAudienceScorable += (rightSideUp)? 1:0;
                   break;
                case 42: case 43: case 44: case 45:
                   blueScoringVisible++;
                   blueScoringScorable += (rightSideUp)? 1:0;
                   break;
                default:
                   break;
            } // switch
        } // for
        
        // Decide whether to declare each of the 4 hive cells "up & scorable".
        // Since an AprilTag in the cluster must be visible before we assess it
        // for being scorable, we only need to look at the scorable count.  The
        // "visible" counters are only there for telemetry debugging.
        redAudienceUp  = (redAudienceScorable  >= 3);  // need 3 of 4 (>=75% confidence)
        redScoringUp   = (redScoringScorable   >= 3);
        blueAudienceUp = (blueAudienceScorable >= 3);
        blueScoringUp  = (blueScoringScorable  >= 3);
        
    } // limelightHiveStatusUpdate

    /*--------------------------------------------------------------------------------------------*/
    public void driveTrainMotors( double frontLeft, double frontRight, double rearLeft, double rearRight )
    {
        frontLeftMotor.setPower( frontLeft );
        frontRightMotor.setPower( frontRight );
        rearLeftMotor.setPower( rearLeft );
        rearRightMotor.setPower( rearRight );
    } // driveTrainMotors

    /*--------------------------------------------------------------------------------------------*/
    public void driveTrainMotorsZero()
    {
        frontLeftMotor.setPower( 0.0 );
        frontRightMotor.setPower( 0.0 );
        rearLeftMotor.setPower( 0.0 );
        rearRightMotor.setPower( 0.0 );
    } // driveTrainMotorsZero

    /*--------------------------------------------------------------------------------------------*/
    public void stopMotion() {
        // Stop all motion;
        frontLeftMotor.setPower(0);
        frontRightMotor.setPower(0);
        rearLeftMotor.setPower(0);
        rearRightMotor.setPower(0);
    }

    /*--------------------------------------------------------------------------------------------*/
    /* setRunToPosition()                                                                         */
    /* - driveY -   true = Drive forward/back; false = Strafe right/left                          */
    /* - distance - how far to move (inches).  Positive is FWD/RIGHT                              */
    public void setRunToPosition( boolean driveY, double distance )
    {
        // Compute how many encoder counts achieves the specified distance
        int moveCounts = (int)(distance * COUNTS_PER_INCH);

        // These motors move the same for front/back or right/left driving
        frontLeftMotorTgt  = frontLeftMotorPos  +  moveCounts;
        frontRightMotorTgt = frontRightMotorPos + (moveCounts * ((driveY)? 1:-1));
        rearLeftMotorTgt   = rearLeftMotorPos   + (moveCounts * ((driveY)? 1:-1));
        rearRightMotorTgt  = rearRightMotorPos  +  moveCounts;

        // Configure target encoder count
        frontLeftMotor.setTargetPosition(  frontLeftMotorTgt  );
        frontRightMotor.setTargetPosition( frontRightMotorTgt );
        rearLeftMotor.setTargetPosition(   rearLeftMotorTgt   );
        rearRightMotor.setTargetPosition(  rearRightMotorTgt  );

        // Enable RUN_TO_POSITION mode
        frontLeftMotor.setMode(  DcMotor.RunMode.RUN_TO_POSITION );
        frontRightMotor.setMode( DcMotor.RunMode.RUN_TO_POSITION );
        rearLeftMotor.setMode(   DcMotor.RunMode.RUN_TO_POSITION );
        rearRightMotor.setMode(  DcMotor.RunMode.RUN_TO_POSITION );
    } // setRunToPosition

    /*--------------------------------------------------------------------------------------------*/
    public void turretPservoSetPosition( double targetPosition )
    {
        //TODO: Update fencing to prevent shooting into cabling (proposed range 0-0.8)
        //      OR allow turret to aim there but prevent shooting at that angle
        if( targetPosition < 0.000 ) targetPosition = 0.000;
        if( targetPosition > 1.000 ) targetPosition = 1.000;
        turretPservo.setPosition(targetPosition);
        // Store this setting so we can track progress of the turret motion
        turretPservoSet  = targetPosition;
        turretPservoBusy = true;
    } // turretPservoSetPosition

    /*--------------------------------------------------------------------------------------------*/
    public void turretNservoSetPosition( double targetPosition )
    {
        if( targetPosition < 0.000 ) targetPosition = 0.000;
        if( targetPosition > 1.000 ) targetPosition = 1.000;
        turretNservo.setPosition(targetPosition);
        // Store this setting so we can track progress of the turret motion
        turretNservoSet  = targetPosition;
        turretNservoBusy = true;
    } // turretNservoSetPosition

    /*--------------------------------------------------------------------------------------------*/

    /**
     * @return true if the position was set successfully, false if range limited.
     */
    public boolean setTurretAngleP(double targetAngleDegrees )
    {
        // do we need to apply a manual offset to the auto-aim angle?
        // (wrap afterward, since the offset can push the angle past +/-180)
        targetAngleDegrees = AngleWrapDegrees( targetAngleDegrees + turretPanglelOffset );

        // convert degrees into servo position setting centered around the init position.
        final double targetAngleCounts = (targetAngleDegrees * TURRET_CTS_PER_DEG) + TURRETP_SERVO_INIT;
        double setAngleCounts = targetAngleCounts;
        // make sure it's within our safe range
//      setAngleCounts = Math.max(setAngleCounts, TURRETP_SERVO_MINU); // We should never be below TURRETP_SERVO_MINU
//      setAngleCounts = Math.min(setAngleCounts, TURRETP_SERVO_MAXU); // We should never exceed TURRETP_SERVO_MAXU
        setAngleCounts = Math.max(setAngleCounts, TURRETP_SERVO_MINH);
        setAngleCounts = Math.min(setAngleCounts, TURRETP_SERVO_MAXH);

        // set pollen turret servo
        turretPservoSetPosition( setAngleCounts );

        // Are we limited from achieving the desired turret angle?
        turretPrangeLimited = (Math.abs(targetAngleCounts - setAngleCounts) > 0.0001d);
        return !turretPrangeLimited;
    } // setTurretAngleP

    /*--------------------------------------------------------------------------------------------*/
    public void updatePinpointFieldPosition() {
        // Request an update from the Pinpoint odometry computer (single I2C read)
        odom.update();
        // Parse for x/y/angle position data
        Pose2D pos = odom.getPosition();  // x,y pos in inch; heading in degrees
        robotGlobalXCoordinatePosition = pos.getX(DistanceUnit.INCH);
        robotGlobalYCoordinatePosition = pos.getY(DistanceUnit.INCH);
        robotOrientationDegrees        = pos.getHeading(AngleUnit.DEGREES);
        // Parse for velocities (inches/sec, degrees/sec)
        robotGlobalXvelocity = odom.getVelX(DistanceUnit.INCH);
        robotGlobalYvelocity = odom.getVelY(DistanceUnit.INCH);
        robotAngleVelocity   = odom.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
        // Currently unused:
        // - Status         = odom.getDeviceStatus()
        // - Reference Rate = odom.getFrequency()
    } // updatePinpointFieldPosition

    /*--------------------------------------------------------------------------------------------*/
    // This function lets us update the Pinpoint odometry X,Y location 
    public void setPinpointFieldPosition( double X, double Y ) {
        odom.setPosX(X, DistanceUnit.INCH);
        odom.setPosY(Y, DistanceUnit.INCH);
        robotGlobalXCoordinatePosition = X;
        robotGlobalYCoordinatePosition = Y;

        turretPanglelOffset = 0.0; // we've updated; reset manual offset to zero
    } // setPinpointFieldPosition

    /*--------------------------------------------------------------------------------------------*/
    /**
     * Empirical flight time of the ball in the air (seconds) versus distance to goal.
     * Replace this placeholder with your own curve fit from stationary-shot testing.
     * Example values:
     *   - ~40 inches (close) → ~0.35 s
     *   - ~80 inches (mid)   → ~0.45 s
     *   - ~120 inches (far)  → ~0.55 s
     */
    private double getFlightTime(double distanceInches) {
        // TODO: Replace with your own polynomial / lookup from video analysis.
        // This linear approximation is a reasonable starting point.
        return 0.25 + 0.0025 * distanceInches;   // tune coefficients as needed
        // Alternative simple constant (if you prefer):
        // return 0.45;
    }

    /*--------------------------------------------------------------------------------------------*/
    public double getShootDistance(Alliance alliance) {
        double currentX = robotGlobalXCoordinatePosition;
        double currentY = robotGlobalYCoordinatePosition;
        double targetX = calculateShootTargetX(alliance);
        double targetY = calculateShootTargetY(alliance);
        // Compute distance to target point inside the goal
        double deltaX = targetX - currentX;
        double deltaY = targetY - currentY;
        double distance = Math.sqrt( Math.pow(deltaX,2) + Math.pow(deltaY,2) );
        return distance;
    } // getShootDistance

    /*--------------------------------------------------------------------------------------------*/
    public double getShootDistance(double targetX, double targetY) {
        double currentX = robotGlobalXCoordinatePosition;
        double currentY = robotGlobalYCoordinatePosition;
        double deltaX = targetX - currentX;
        double deltaY = targetY - currentY;
        return Math.sqrt( Math.pow(deltaX,2) + Math.pow(deltaY,2) );
    } // getShootDistance

    /*--------------------------------------------------------------------------------------------*/
    // Convert distance from goal (inches) into a velocity [ticks/sec] for our shooter motors.
    //
    // ESTIMATE ONLY!  Anchored to our tuned autonomous shots (1390 at both ~34" and ~41"); all
    // other distances are extrapolated.  TODO: replace with a curve fit of measured shots.
    //
    // For a fixed launch angle A and goal height H above the shooter (ignoring air drag):
    //    v^2 = g*d^2 / (2*cos(A)^2 * (d*tan(A) - H))
    // Needing the same v at distances d1 and d2 means tan(A)/H = (d1+d2)/(d1*d2) = K, so
    //    v^2 is proportional to d^2 / (K*d - 1)      (A and H don't need to be known)
    private static final double SHOT_CAL_D1       = 34.0;    // inches
    private static final double SHOT_CAL_D2       = 41.0;    // inches
    private static final double SHOT_CAL_VELOCITY = 1390.0;  // ticks/sec (at both distances)
    public  static final double SHOT_MIN_DISTANCE = 33.0;    // inches (the curve blows up close in)
    private static final double SHOT_MAX_DISTANCE = 90.0;    // inches

    public double computeShootVelocity(double distance) {
        double K = (SHOT_CAL_D1 + SHOT_CAL_D2) / (SHOT_CAL_D1 * SHOT_CAL_D2);
        double d = Math.min( Math.max(distance, SHOT_MIN_DISTANCE), SHOT_MAX_DISTANCE );
        double shape    = (d * d) / (K * d - 1.0);
        double shapeCal = (SHOT_CAL_D2 * SHOT_CAL_D2) / (K * SHOT_CAL_D2 - 1.0);
        double velocity = SHOT_CAL_VELOCITY * Math.sqrt( shape / shapeCal );
        return Math.round( velocity / 10.0 ) * 10.0;  // so odometry jitter doesn't keep changing it
    } // computeShootVelocity

    // Compute the expected shooter motor velocity [ticks/sec] for the specified power setting
    private double computeShooterVelocity(double shooterMotorsSet) {
        // velocity = -43396x^3 + 69296x^2 - 34252x + 6395.3
        double x = shooterMotorsSet;
        double velocity = 6395.3 + (-34252 * x) + (69296 * Math.pow(x,2)) + (-43396 * Math.pow(x,3));
        velocity = Math.max(velocity, 1040); // We should never be below 1040
        velocity = Math.min(velocity, 1400); // We should never exceed 1400
        return velocity;
    } // computeShooterVelocity

    /*--------------------------------------------------------------------------------------------*/
    public double getShootAngleDeg(double targetX, double targetY) {
        double deltaX = targetX - robotGlobalXCoordinatePosition;
        double deltaY = targetY - robotGlobalYCoordinatePosition;
        double targetFromStraight = Math.toDegrees( Math.atan2(deltaY,deltaX) );
        return AngleWrapDegrees(targetFromStraight - robotOrientationDegrees);
    } // getShootAngleDeg

    /*--------------------------------------------------------------------------------------------*/
    // Extra turret angle [degrees] needed because the robot is moving (add to getShootAngleDeg).
    //  - LAG:   the robot keeps moving/turning while the turret catches up, so aim from where
    //           the robot will be, not where it is.
    //  - DRIFT: the ball keeps the robot's velocity in flight, so aim at a "virtual target"
    //           shifted the opposite way by velocity x flight time (see getFlightTime).
    // NOTE: assumes the Pinpoint X/Y velocities are FIELD-relative (not forward/strafe).
    private static final double LEAD_LAG_SECONDS      = 0.15;  // TODO: tune (spin slowly in place)
    private static final double LEAD_MIN_SPEED        = 2.0;   // in/sec;  ignore sensor noise when parked
    private static final double LEAD_MIN_ANGULAR_RATE = 3.0;   // deg/sec; ignore sensor noise when parked
    private static final double LEAD_MAX_DEG          = 20.0;  // limit in case of bad velocity data

    public double getShootLeadDeg(double targetX, double targetY) {
        if( !isOutsideCell(targetX) ) return 0.0;  // no shot possible from here
        double velX = robotGlobalXvelocity;
        double velY = robotGlobalYvelocity;
        double turnRate = robotAngleVelocity;
        if( Math.hypot(velX, velY) < LEAD_MIN_SPEED ) { velX = 0.0;  velY = 0.0; }
        if( Math.abs(turnRate) < LEAD_MIN_ANGULAR_RATE ) { turnRate = 0.0; }
        // Lag and drift both shift the target relative to the robot by velocity x time
        double leadSeconds = LEAD_LAG_SECONDS + getFlightTime( getShootDistance(targetX, targetY) );
        double movingAngle = getShootAngleDeg( targetX - velX * leadSeconds, targetY - velY * leadSeconds );
        double leadDeg = AngleWrapDegrees( movingAngle - getShootAngleDeg(targetX, targetY) )
                       - turnRate * LEAD_LAG_SECONDS;
        return Math.max( -LEAD_MAX_DEG, Math.min(LEAD_MAX_DEG, leadDeg) );
    } // getShootLeadDeg

    /*--------------------------------------------------------------------------------------------*/
    public double AngleWrapDegrees(double angleDegrees) {
        while (angleDegrees < -180.0) {
            angleDegrees += 360.0;
        }
        while (angleDegrees > 180.0) {
            angleDegrees -= 360.0;
        }
        return angleDegrees;
    } // AngleWrapDegrees

    /*--------------------------------------------------------------------------------------------*/
    // Hive cells only open outward (away from midfield).  Are we on the open side of the cell at
    // this X location?  (no shot is possible from the closed side)
    public boolean isOutsideCell(double cellX) {
        double robotX = robotGlobalXCoordinatePosition;
        return (cellX > 0) ? (robotX > cellX) : (robotX < cellX);
    } // isOutsideCell

    /*--------------------------------------------------------------------------------------------*/
    private double calculateShootTargetX(Alliance alliance) {
        // Audience scoring zone (+X side, x > 0) vs Scoring Table scoring zone (-X side, x <= 0)
        return (robotGlobalXCoordinatePosition > 0) ? +18.0 : -18.0;
    }// calculateShootTargetX

    /*--------------------------------------------------------------------------------------------*/
    private double calculateShootTargetY(Alliance alliance) {
        // Blue alliance (+Y side) vs Red alliance (-Y side)
        return (alliance == Alliance.BLUE) ? +12.0 : -12.0;
    } // calculateShootTargetY

    /*--------------------------------------------------------------------------------------------*/
/*
    void processTurretAutoAim() {

        Alliance alliance = (blueAlliance) ? Alliance.BLUE : Alliance.RED;

        // ----------------------------------------------------------------------------
        // 1. Predict where the robot (and shooter) will be when the ball actually exits
        // ----------------------------------------------------------------------------
        double X_pred = robotGlobalXCoordinatePosition + robotGlobalXvelocity * TSHOOT_SECONDS;
        double Y_pred = robotGlobalYCoordinatePosition + robotGlobalYvelocity * TSHOOT_SECONDS;
        double Angle_pred = robotOrientationDegrees + robotAngleVelocity * TSHOOT_SECONDS;

        // ----------------------------------------------------------------------------
        // 2. Initial flight-time guess (using predicted position)
        // ----------------------------------------------------------------------------
        double initialDistance = getDistanceToTarget(X_pred, Y_pred, alliance);
        double T_flight = getFlightTime(initialDistance);

        // Launch-point velocity in global frame.
        // (We use the robot-center velocity directly. If your shooter exit is offset
        // from the odometry center, you can add the rotational term here:
        //    double omegaRad = Math.toRadians(robotAngleVelocity);
        //    double rX_global = ... (rotate your shooter offset by current heading)
        //    Vx_lp += -omegaRad * rY_global;
        //    Vy_lp += +omegaRad * rX_global;
        // For most turret designs the effect is small, so we keep it simple.)
        double Vx_lp = robotGlobalXvelocity;
        double Vy_lp = robotGlobalYvelocity;

        // ----------------------------------------------------------------------------
        // 3. Iterate to find the virtual goal position (velocity compensation)
        // ----------------------------------------------------------------------------
        double virtualGx = 0.0;
        double virtualGy = 0.0;
        double D_virtual = initialDistance;

        for (int i = 0; i < VELOCITY_COMPENSATION_ITERATIONS; i++) {
            double targetX = (alliance == Alliance.BLUE) ? 60.0 : 60.0;
            double targetY = (alliance == Alliance.BLUE) ? 60.0 : -60.0;

            // Virtual goal = real goal - (launch velocity × flight time)
            virtualGx = targetX - Vx_lp * T_flight;
            virtualGy = targetY - Vy_lp * T_flight;

            // New distance from predicted robot position to the virtual goal
            double deltaX = virtualGx - X_pred;
            double deltaY = virtualGy - Y_pred;
            D_virtual = Math.sqrt(deltaX * deltaX + deltaY * deltaY);

            // Update flight-time estimate with the new virtual distance
            T_flight = getFlightTime(D_virtual);
        }

        // ----------------------------------------------------------------------------
        // 4. Use the EXACT same stationary polynomial on the virtual distance
        //    (this is the magic - no new curve fit needed!)
        // ----------------------------------------------------------------------------
        double shooterPower = computeShooterPower(D_virtual);

        // ----------------------------------------------------------------------------
        // 5. Compute turret angle to the virtual goal from the predicted robot heading
        // ----------------------------------------------------------------------------
        double virtualDeltaX = virtualGx - X_pred;
        double virtualDeltaY = virtualGy - Y_pred;
        double targetFromStraight = Math.toDegrees(Math.atan2(virtualDeltaY, virtualDeltaX));
        double odoShootAngleDeg = targetFromStraight - Angle_pred;

        // ----------------------------------------------------------------------------
        // 6. Command the hardware (exactly like before)
        // ----------------------------------------------------------------------------
        setTurretAngle(odoShootAngleDeg);
        shooterMotorsSetPower(shooterPower);
    } // processTurretAutoAim
*/

    /*--------------------------------------------------------------------------------------------*/
    // 0.0 = 3.141V,   0.5 = 1.655V,   1.0 = 0.167V
    public double computeAxonPos( double measuredVoltage )
    {
        double Vscale  = -0.336247;
        double Poffset = 1.05626;
        return ((measuredVoltage * Vscale) + Poffset);
    } // computeAxonPos

    /*--------------------------------------------------------------------------------------------*/
    public double computeAxonAngle( double currentPos, double centerPos, double countsPerDeg )
    {
        // Convert servo feedback COUNTS (0..1) into DEGREES (-180 to +180)
        double curAngle = ((currentPos - centerPos) / countsPerDeg);
        // Handle any angle wraparound 
        return ((curAngle + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    } // computeAxonAngle

    /*--------------------------------------------------------------------------------------------*/
    /***
     *
     * waitForTick implements a periodic delay. However, this acts like a metronome with a regular
     * periodic tick.  This is used to compensate for varying processing times for each cycle.
     * The function looks at the elapsed cycle time, and sleeps for the remaining time interval.
     *
     * @param periodMs  Length of wait cycle in mSec.
     */
    public void waitForTick(long periodMs) {

        long  remaining = periodMs - (long)period.milliseconds();

        // sleep for the remaining portion of the regular cycle period.
        if (remaining > 0) {
            try {
                sleep(remaining);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }

        // Reset the cycle clock for the next pass.
        period.reset();
    } /* waitForTick() */

} /* HardwareBuzzBot */
