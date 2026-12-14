#include "main.h"
#include "lemlib/api.hpp"
#define ALIGN_DIST 10
#define SCORING_DIST 1.75
#define NORTH 1
#define EAST 2
#define SOUTH 3
#define WEST 4


pros::adi::DigitalOut claw_pnematic('A'); 
float Focal_Length = 172; //Constant for AprilTag proccesing
float April_Tag_Size = 1.0f; //This describes what the size in inches the AprilTag is, as it can change in size every year
float AprilTag_Angle_Trim = lemlib::degToRad(3.8);  // adjust for difference in angle between robot and sensor
float AprilTag_X_offset = 0.0f;
float AprilTag_Y_offset =  -2.0f;
lemlib::PID Lift_Pid(0,0,0,0,false);
int lift_target = 0;
int intake_height = 245;  // starting height and intake height
int intake_on_off = 0;
int controller_enable = 1;
int color_is_blue = 0;
int first_lift = 1;
bool lift_tared = false;
double tuning_constant = 10.0f;

void left_button_pressed() {color_is_blue = 0; pros::screen::set_eraser(0x00FF0000); pros::screen::erase();}
void right_button_pressed() {color_is_blue = 1; pros::screen::set_eraser(0x000000FF); pros::screen::erase();}

enum class  MacroStates {
        LOOKING,
        GRAB,
        SCORE,
        LIFT_STATES,
        LIFT_RESET,
        IDLE
};

int lift_level = 0; // for Lift state state
int Max_Height = 10;  // for lift states
u_int32_t timer = pros::millis(); // timer for state changes
float ypos_for_states; //for resetting lift after scoring and backing up
MacroStates state = MacroStates::IDLE;
//int lift_heights[12]={0,400,650,700,900,1300,1500,1850,2000,2350,2600,2700};
int lift_heights[12]={0,450/3,680/3,750/3,1000/3,1350/3,1550/3,1900/3,2100/3,2400/3,2600/3,2700/3};
//Structure we will use later for a bunch of variables needed for AprilTag proccesing. 
struct Tag_Detection
{
   float Distance_To_AprilTag_In;
   float Robot_to_AprilTag_Angle;
   float Pixel_width;
   int Tag_ID;
   bool Tag_Valid; 
};

//Structure that we will use for moving to each goal using AprilTags
struct Goal_Info
{
    float Goal_x;
    float Goal_y;
    float Goal_Height;
    int Goal_AprilTag_Number;
};

Goal_Info goals[9] = {
    {70.20,70.20,8.77,0},
    {23.11,93.75,5.77,1},
    {23.11,46.66,3.25,2},
    {46.66,23.11,3.25,3},
    {93.75,23.11,5.77,4},
    {117.30,46.66,5.77,1},
    {117.30,93.75,3.25,2},
    {93.75,117.30,3.25,3},
    {46.66,117.30,5.77,4}
};

Tag_Detection AprilTagProccesing (const auto& AprilTag_Object){
    Tag_Detection Outcome;
    Outcome.Tag_ID = AprilTag_Object.id;
    auto& o = AprilTag_Object.object.tag;
    float top       = std::hypot(o.x1-o.x0, o.y1-o.y0);  
    float bottom    = std::hypot(o.x3-o.x2, o.y3-o.y2);
    float left      = std::hypot(o.x0-o.x3, o.y0-o.y3);
    float right     = std::hypot(o.x1-o.x2, o.y1-o.y2);         
    float Average_Edge_Length = (top+bottom+left+right)/4.0f;
    Outcome.Pixel_width = Average_Edge_Length;
    Outcome.Distance_To_AprilTag_In = Focal_Length*April_Tag_Size/((top+bottom)/2.0f);
    float Average_x_cord = (o.x0+o.x1+o.x2+o.x3)/4.0f;
    Outcome.Robot_to_AprilTag_Angle = lemlib::radToDeg(std::atan2(Average_x_cord - 160, Focal_Length)-AprilTag_Angle_Trim);
    Outcome.Tag_Valid = (Average_Edge_Length > 20);
    return Outcome;
}

pros::MotorGroup left_motors({-6,-15}, pros::MotorGearset::blue); // left motors on ports 2 and 6
pros::MotorGroup right_motors({10,5}, pros::MotorGearset::blue); // right motors on ports 5 and 9
pros::Controller controller(pros::E_CONTROLLER_MASTER); 
// drivetrain settings
lemlib::Drivetrain drivetrain(&left_motors, // left motor group
                              &right_motors, // right motor group
                              10, // 10 inch track width
                              lemlib::Omniwheel::NEW_275, // using new 3.25" omnis
                              450, // drivetrain rpm is 450
                              2 // horizontal drift is 2 (for now)
);

pros::MotorGroup liftMotors({-3,7}, pros::MotorGearset::green,pros::v5::MotorEncoderUnits::degrees);
pros::Motor Scoring_Rollers({11}, pros::MotorGearset::green,pros::v5::MotorEncoderUnits::degrees);
pros::Motor Intake_Rollers({17}, pros::MotorGearset::blue,pros::v5::MotorEncoderUnits::degrees);

// create an imu on port 15
pros::Imu imu(9);
//pros::Distance scoring_dist_sensor(5); 
// create a v5 rotation sensor on ports 19 & 20
pros::Rotation vert_rotation_sensor(13);
pros::Rotation horv_rotation_sensor(2);
pros::Rotation lift_rotation_sensor(14);
pros::Distance lift_intake_sensor(1);
pros::Optical left_color_sensor(18);
pros::Optical right_color_sensor(19);
// vertical tracking wheel
lemlib::TrackingWheel vertical_tracking_wheel(&vert_rotation_sensor, lemlib::Omniwheel::NEW_2, -.02);
lemlib::TrackingWheel horizontal_tracking_wheel(&horv_rotation_sensor, lemlib::Omniwheel::NEW_2, 1.32);


lemlib::OdomSensors sensors(&vertical_tracking_wheel, // vertical tracking wheel 1, set to null
                            nullptr, // vertical tracking wheel 2, set to nullptr as we are using IMEs
                            &horizontal_tracking_wheel, // horizontal tracking wheel 1
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// lateral PID controller
lemlib::ControllerSettings lateral_controller(10, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              3, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(2, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              10, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

// create the chassis
lemlib::Chassis chassis(drivetrain, // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors // odometry sensors
);

pros::AIVision aivision(12);

void screen_task_function() {

    aivision.enable_detection_types(pros::AivisionModeType::tags);
    aivision.set_tag_family(pros::AivisionTagFamily::tag_21H7);
    float width_of_tag;

    while (true) {
        // print robot location to the brain screen
        pros::lcd::print(0, "X: %f dist_intake: %d", chassis.getPose().x, lift_intake_sensor.get_distance()); // x
        pros::lcd::print(1, "Y: %f proximity: %d", chassis.getPose().y, left_color_sensor.get_proximity()); // y
        pros::lcd::print(2, "Theta: %f color_is_blue: %d", chassis.getPose().theta, color_is_blue); // heading
            
        auto objects = aivision.get_all_objects();

        if(objects.empty()) {
            pros::lcd::print(3,"tag\n");
            pros::lcd::print(4,"id %d\n");

            pros::lcd::print(7,"distance:     valid?   RtTA:     \n");
        }
        else {
            for (auto &object : objects) {
                if (pros::AIVision::is_type(object, pros::AivisionDetectType::tag)) {
                    pros::lcd::print(3,"tag\n");
                    pros::lcd::print(4, "id %d\n", object.id);
                    pros::lcd::print(5, "%d %d %d %d %d %d %d %d\n", object.object.tag.x0, object.object.tag.y0, object.object.tag.x1, object.object.tag.y1, object.object.tag.x2, object.object.tag.y2, object.object.tag.x3, object.object.tag.y3);
                    width_of_tag = (sqrt(std::pow(object.object.tag.y1-object.object.tag.y0,2)+std::pow(object.object.tag.x1-object.object.tag.x0,2)) + 
                    sqrt(std::pow(object.object.tag.y3-object.object.tag.y2,2)+std::pow(object.object.tag.x3-object.object.tag.x2,2))) / 2;
                    pros::lcd::print(6, "%f %f %f\n", Focal_Length, April_Tag_Size, width_of_tag);
                    Tag_Detection myTag = AprilTagProccesing(object);
                    pros::lcd::print(7, "distance: %.2f valid? %d RtTA: %.2f\n", Focal_Length * April_Tag_Size / width_of_tag, myTag.Tag_Valid,lemlib::radToDeg(myTag.Robot_to_AprilTag_Angle));
                    // pros::lcd::print(7, "Robot to April Tag Angle: %f", myTag.Robot_to_AprilTag_Angle);
                    
                }
            }
        }
        pros::delay(50);
    }
}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */

void AprilTag_move_to_score(int goal_Number, int direction) {

    float delta_y;
    float delta_x;

    float scoring_x = goals[goal_Number].Goal_x;
    float scoring_y = goals[goal_Number].Goal_y;
    int scoring_angle;
    
    //Sets the x and y to move to the goal that is depicted by the goal number - score on the face from direction
    if(direction==NORTH){
    scoring_y += SCORING_DIST;
    scoring_angle = 0;
    }
    if(direction==SOUTH){
    scoring_y -= SCORING_DIST;
    scoring_angle = 180;
    }
    if(direction==EAST){
    scoring_x += SCORING_DIST;
    scoring_angle = 90;
    }
    if(direction==WEST){
    scoring_x -= SCORING_DIST;
    scoring_angle = -90;
    }

    auto objects = aivision.get_all_objects();
        

    for(int i=0;i<10;i++){
        if(!objects.empty()) {
            break;
        }    

        if(i == 9) {
        pros::lcd::print(5, "We never found the tag");    
        return;
        }
        pros::delay(50);
        objects = aivision.get_all_objects();

    }
 
    Tag_Detection myTag = AprilTagProccesing(objects[0]);

    //This finds the delta x that is needed to move the vision sensor to the target
    delta_x = myTag.Distance_To_AprilTag_In*sin(lemlib::degToRad(chassis.getPose().theta+myTag.Robot_to_AprilTag_Angle)) + 
                //This translates the AI vision sensor point into the robots center using a x and a y offset 
                cos(lemlib::degToRad(chassis.getPose().theta))*AprilTag_X_offset + 
                sin(lemlib::degToRad(chassis.getPose().theta))*AprilTag_Y_offset;
    delta_y = myTag.Distance_To_AprilTag_In*cos(lemlib::degToRad(chassis.getPose().theta+myTag.Robot_to_AprilTag_Angle)) + 
                cos(lemlib::degToRad(chassis.getPose().theta))*AprilTag_Y_offset - 
                sin(lemlib::degToRad(chassis.getPose().theta))*AprilTag_X_offset;

    pros::lcd::print(5, "a_x:%.2f  a_y:%.2f  start_dist:%.2f\n", roundf(100*chassis.getPose().x)/100, roundf(100*chassis.getPose().y)/100, roundf(100*myTag.Distance_To_AprilTag_In)/100);
    pros::lcd::print(6, "dx:%.2f  dy:%.2f  d_angle:%.2f\n", roundf(100*delta_x)/100, roundf(100*delta_y)/100, roundf(100*myTag.Robot_to_AprilTag_Angle)/100);

    chassis.setPose(scoring_x+delta_x,scoring_y+delta_y, chassis.getPose().theta);
    chassis.moveToPose(scoring_x,scoring_y, scoring_angle, 3000, {.forwards = false});
    
    
}

void Score_In_Goal(int goal_Number, int direction) {

    int align_x = goals[goal_Number].Goal_x;
    int align_y = goals[goal_Number].Goal_y;
    int align_angle;
    
    //Sets the x and y to move to the goal that is depicted by the goal number - score on the face from direction
    if(direction==NORTH){
        align_y += ALIGN_DIST;
        align_angle = 0;
    }
    if(direction==SOUTH){
        align_y -= ALIGN_DIST;
        align_angle = 180;
    }
    if(direction==EAST){
        align_x += ALIGN_DIST;
        align_angle = 90;
    }
    if(direction==WEST){
        align_x -= ALIGN_DIST;
        align_angle = -90;
    }

    chassis.moveToPose(align_x,align_y,align_angle,5000, {.forwards = false});
    chassis.waitUntilDone();

    /*wristMotor.move(127); // Move full speed up
    pros::delay(500);  
    wristMotor.move(0);
    liftMotors.move(127);
    while (scoring_dist_sensor.get_distance()>20) {

        pros::delay(10);
    }

    pros::delay(1000);
    liftMotors.move(0);
    */

    AprilTag_move_to_score(goal_Number, direction);

    /*Scoring_Rollers.move(-127);
    pros::delay(1000);
    Scoring_Rollers.move(0);
*/}

extern const char* auto_names[] = {"auto_1", "auto_2"};
extern const int auton_count = 2;
extern int selected_auto = 0;

void auto_1() {

    //chassis.moveToPose(0, 40, 0, 3000);
    //chassis.waitUntilDone();
    
    //chassis.setPose(61,-7,180);
    //Score_In_Goal(3,EAST);

// chassis.setPose(135,72,90);

chassis.setPose(70,9,180);

state = MacroStates::GRAB;

pros::delay(1000);

lift_level = 1;
state = MacroStates::LIFT_STATES;

chassis.moveToPoint(70,22,3000,{.forwards = false});
chassis.waitUntilDone();

chassis.turnToHeading(-90, 1000);

chassis.moveToPoint(85,27,3000,{.forwards = false});
pros::delay(1000);
state = MacroStates::SCORE;

chassis.waitUntilDone();

pros::delay(1000);

//chassis.moveToPoint(70,58,3000);
//chassis.waitUntilDone();

/*
chassis.moveToPoint(124,72,3000);
chassis.waitUntilDone();

chassis.turnToHeading(-135, 1000);

chassis.moveToPoint(124,72,3000);
chassis.waitUntilDone();

chassis.moveToPoint(110,61,3000);
chassis.waitUntilDone();

state = MacroStates::LIFTING_INTAKE;

chassis.arcade(20,0);

while (state != MacroStates::FLOOR_AND_LOADER_INTAKE)
{
    pros::delay(25);
}

chassis.cancelAllMotions();
chassis.arcade(0,0);
pros::delay(2000);
chassis.turnToHeading(-45, 1000);

lift_level = 2;
state = MacroStates::LIFT_STATES;

chassis.moveToPoint(120,57,1000,{.forwards = false, .maxSpeed = 100});
chassis.waitUntilDone();

state = MacroStates::SCORE;
pros::delay(1000);

*/

/*chassis.moveToPoint(72,68,3000);
chassis.waitUntilDone();
*/

}

void auto_2() {

    chassis.turnToHeading(90, 3000);
    chassis.waitUntilDone();
    chassis.turnToHeading(0, 3000);
    chassis.waitUntilDone();
}

void auton_selector() {

    while (true)
    {
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT))
        {
            selected_auto = (selected_auto - 1 + auton_count) % auton_count;
            pros::delay(100);  
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT))
        {
            selected_auto = (selected_auto + 1) % auton_count;
            pros::delay(100);
        }
        
        //controller.clear();
        //pros::delay(50);
        controller.set_text(0,0, auto_names[selected_auto]);
        
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X) && 
            controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)){
            pros::delay(50);
            controller.set_text(0,0,"The chosen:");
            pros::delay(50);
            controller.set_text(1,0, auto_names[selected_auto]);
            return;
            }
    
        pros::delay(50);  
    }
}

void macro_state() {
    while (true) {

        Scoring_Rollers.move(0);
            if (color_is_blue == 1)
            {
                if (((left_color_sensor.get_hue()<120) && left_color_sensor.get_proximity()>=255) || 
                (right_color_sensor.get_hue()<120 && right_color_sensor.get_proximity()>=255)) {
                    Intake_Rollers.move(80);
                } else {
                    Intake_Rollers.move(0);
                }
            } else {
                if ((((left_color_sensor.get_hue()<330) && (left_color_sensor.get_hue()>35)) && left_color_sensor.get_proximity()>=255) 
                || (((right_color_sensor.get_hue()<330) && (right_color_sensor.get_hue()>35)) && right_color_sensor.get_proximity()>=255)) {
                    Intake_Rollers.move(80);
                } else {
                    Intake_Rollers.move(0);
                }
            }
                        

        switch (state)
        {
        case MacroStates::IDLE:
            
            //lift_intake.set_value(false); 
        break;

        /*case MacroStates::LIFTING_INTAKE:
    
            liftMotors.move_absolute(intake_height,127);
            wristMotor.move_absolute(35,127);
            pros::delay(50);
            lift_intake.set_value(true);
            Intake_Rollers.move(-127);
            Scoring_Rollers.move(127);
            
            if(lift_intake_sensor.get_distance() <= 200){
               controller_enable = 0;
               chassis.arcade(-127,0);
               pros::delay(100);
               chassis.cancelMotion();
               lift_intake.set_value(false);
               intake_on_off = 1;
               state = MacroStates::FLOOR_AND_LOADER_INTAKE;
               controller_enable = 1;
            }
            break; 
        */                
        /*case MacroStates::FLOOR_AND_LOADER_INTAKE:
            liftMotors.move_absolute(intake_height,127);
            wristMotor.move_absolute(35,127);
            Intake_Rollers.move(-127*intake_on_off); 
            Scoring_Rollers.move(127);
            pros::delay(50);
            if(abs(Intake_Rollers.get_actual_velocity())<20) {
                Intake_Rollers.move(127*intake_on_off);
                pros::delay(100);
                Intake_Rollers.move(-127*intake_on_off);
            }
            break;
        */
        /*case MacroStates::FLOOR_AND_LOADER_OUTAKE:
            liftMotors.move_absolute(intake_height,127);
            wristMotor.move_absolute(25,127);
            Intake_Rollers.move(127);
            Scoring_Rollers.move(-127); 
            break;
        */
        
        case MacroStates::LOOKING:
           /* Intake_Rollers.move(0);
            Scoring_Rollers.move(0);
            wristMotor.move_absolute(630,127);
            pros::delay(0);                        // Add delay if needed
            liftMotors.move_absolute(0,127);
            */

           //Changes the distance from the stack that we want to grab based off the velocity of the robot 
           if (lift_intake_sensor.get_distance()<15.0+(vert_rotation_sensor.get_velocity()/36000.0*2.0*3.14159*27.0*-1.0*tuning_constant))
           {
            state = MacroStates::GRAB; 
            }
           
            break;

        case MacroStates::GRAB:
            claw_pnematic.set_value(false);

            //if(liftMotors.get_position() < 50)
                liftMotors.move_absolute(66,127);
            
            break;

        case MacroStates::SCORE:
        
        liftMotors.move(-42);
        pros::delay(100);
        liftMotors.move(0);
        claw_pnematic.set_value(true);
        ypos_for_states = vertical_tracking_wheel.getDistanceTraveled();
        state = MacroStates::LIFT_RESET;
        
        break;        
            
        /*case MacroStates::STACK_INTAKE:
            Scoring_Rollers.move(127);
            wristMotor.move_absolute(240,127);
            pros::delay(500);
            wristMotor.move_absolute(360,127);
            state = MacroStates::IDLE;
            break;

        case MacroStates::SCORE:
            Scoring_Rollers.move(-127);
            pros::delay(150);
            Scoring_Rollers.move(0);
            wristMotor.move_absolute(540,127);
            ypos_for_states = vertical_tracking_wheel.getDistanceTraveled();
            state = MacroStates::LIFT_RESET;
            break;
        */
        
        case MacroStates::LIFT_RESET:
            if(fabs(vertical_tracking_wheel.getDistanceTraveled() - ypos_for_states) > 8)
            {
                liftMotors.move_absolute(lift_heights[0],127);
                state = MacroStates::LOOKING;
            }
            break;

        case MacroStates::LIFT_STATES:
            
            //lift_intake.set_value(false);
            //wristMotor.move_absolute(375,127);
            //Intake_Rollers.move(0);
            //Scoring_Rollers.move(15);
            liftMotors.move_absolute(lift_heights[lift_level],127);
            break;
    }

    pros::delay(10);
    }
}   

/*void lift_pid() {

    int lift_target = (lift_heights[lift_level],127);
    
    float lift_error = (lift_target-lift_rotation_sensor.get_position());
     
    float power = lift.update(lift_error);

}
*/

void initialize() {
    pros::lcd::initialize();

    pros::lcd::register_btn0_cb(left_button_pressed);
    pros::lcd::register_btn2_cb(right_button_pressed);
    left_color_sensor.set_led_pwm(100);
    right_color_sensor.set_led_pwm(100);
    
    controller.clear();
    pros::delay(50);                       
    //controller.set_text(0,0,"Hi Andrew");
    //auton_selector();

    chassis.calibrate(); // calibrate sensors
    // print position to brain screen
    static pros::Task screen_task = pros::Task(screen_task_function);

    chassis.setPose (0,0,0);

    static pros::Task macro_task(macro_state);

}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {

    liftMotors.tare_position_all();
    lift_tared = true;
    pros::delay(50);
    
    auto_1();

}

    /*
    switch(selected_auto) {
        case 0: 
            auto_1();
            break;
        case 1:
            auto_2();
            break;
        default:
            controller.set_text(0,0,"Err: Auto Sel");

    }
            */
 


/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
    
    // Scoring_Rollers.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    if(!lift_tared) {
        liftMotors.tare_position_all();
        lift_tared = true;
    }

    state = MacroStates::GRAB;

    
    while (true) {
        
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B))
        {
            if (color_is_blue == 1)
            {
                color_is_blue = 0;
            } else {
                color_is_blue = 1;
            }
            
        }
    

        if (!pros::competition::is_connected() &&
            controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y) && 
            controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)){
                autonomous();
        }
        
        // get left y and right x positions
        int leftY = -controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

        // move the robot
        if (controller_enable == 1){
            /*if(state == MacroStates::LIFTING_INTAKE && leftY > 20)
            {
                chassis.arcade(20,rightX);
            */
                chassis.arcade(leftY, rightX);
            }
    

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
            if(state == MacroStates::LOOKING) {
                state = MacroStates::GRAB;
            } else if (state == MacroStates::LIFT_RESET) {
                // do nothing
            } else { 
                state = MacroStates::SCORE;
            }
        }

       /* if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT))  {
            state = MacroStates::IDLE;
        } */
        
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1))
        {

            state = MacroStates::LIFT_STATES;

            if (lift_level < Max_Height)
            {
                lift_level += 1;
            }
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2))
        {        
            if (state != MacroStates::LIFT_STATES) lift_level = 1;
            else if (lift_level >= 1) lift_level -= 1;
            state = MacroStates::LIFT_STATES;
        }
    
    controller.set_text(2,0," L " + 
                            std::to_string(static_cast<int>(std::max(liftMotors.get_temperature(0),liftMotors.get_temperature(1)))) + 
                            " D " + std::to_string(static_cast<int>(std::max(
                                    std::max(drivetrain.leftMotors->get_temperature(0), drivetrain.leftMotors->get_temperature(1)),
                                    std::max(drivetrain.rightMotors->get_temperature(0), drivetrain.rightMotors->get_temperature(1))))) + 
                            " " + (color_is_blue == 1 ? "Blue" : "Red "));

        
    // controller.set_text(1,0, std::to_string ((int)color_is_blue) = (color_is_blue == 1) ? "Blue" : "Red ");
    //  " - Over temp? " + (intake.is_over_temp() ? "YES" : "NO")););
    // master.set_text(1,0,"Test2");
    // master.set_text(2,0,"Test3");

        // delay to save resources

        pros::delay(25);                            // Run for 20 ms then update
    }
}


