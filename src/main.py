#region VEXcode Generated Robot Configuration
from vex import *
import urandom
import math

# Brain should be defined by default
brain=Brain()

# Robot configuration code
LeftFront = Motor(Ports.PORT1, GearSetting.RATIO_18_1, True)
LeftMiddle = Motor(Ports.PORT2, GearSetting.RATIO_18_1, True)
LeftBack = Motor(Ports.PORT4, GearSetting.RATIO_18_1, False)
RightFront = Motor(Ports.PORT11, GearSetting.RATIO_18_1, True)
RightMiddle = Motor(Ports.PORT14, GearSetting.RATIO_18_1, True)
RightBack = Motor(Ports.PORT18, GearSetting.RATIO_18_1, False)
inertial_21 = Inertial(Ports.PORT21)
# vex-vision-config:begin
vision_8__BLUECUBE = Signature(1, -4395, -3623, -4009,6963, 7791, 7377,1.6, 0)
vision_8__REDCUBE = Signature(2, 9021, 10837, 9929,-1605, -861, -1233,5, 0)
vision_8 = Vision(Ports.PORT8, 50, vision_8__BLUECUBE, vision_8__REDCUBE)
# vex-vision-config:end
launcher = Motor(Ports.PORT7, GearSetting.RATIO_6_1, False)
intake = Motor(Ports.PORT19, GearSetting.RATIO_6_1, False)
piston_wall = DigitalOut(brain.three_wire_port.e)
piston_mid = DigitalOut(brain.three_wire_port.h)
piston_descore = DigitalOut(brain.three_wire_port.c)
controller_1 = Controller(PRIMARY)


# wait for rotation sensor to fully initialize
wait(30, MSEC)


# Make random actually random
def initializeRandomSeed():
    wait(100, MSEC)
    random = brain.battery.voltage(MV) + brain.battery.current(CurrentUnits.AMP) * 100 + brain.timer.system_high_res()
    urandom.seed(int(random))
      
# Set random seed 
initializeRandomSeed()


def play_vexcode_sound(sound_name):
    # Helper to make playing sounds from the V5 in VEXcode easier and
    # keeps the code cleaner by making it clear what is happening.
    print("VEXPlaySound:" + sound_name)
    wait(5, MSEC)

# add a small delay to make sure we don't print in the middle of the REPL header
wait(200, MSEC)
# clear the console to make sure we don't have the REPL in the console
print("\033[2J")



# define variables used for controlling motors based on controller inputs
controller_1_left_shoulder_control_motors_stopped = True
controller_1_right_shoulder_control_motors_stopped = True

# define a task that will handle monitoring inputs from controller_1
def rc_auto_loop_function_controller_1():
    global controller_1_left_shoulder_control_motors_stopped, controller_1_right_shoulder_control_motors_stopped, remote_control_code_enabled
    # process the controller input every 20 milliseconds
    # update the motors based on the input values
    while True:
        if remote_control_code_enabled:
            # check the buttonL1/buttonL2 status
            # to control arm
            if controller_1.buttonL1.pressing():
                intake.spin(FORWARD)
                controller_1_left_shoulder_control_motors_stopped = False
            elif controller_1.buttonL2.pressing():
                intake.spin(REVERSE)
                controller_1_left_shoulder_control_motors_stopped = False
            elif not controller_1_left_shoulder_control_motors_stopped:
                intake.stop()
                # set the toggle so that we don't constantly tell the motor to stop when
                # the buttons are released
                controller_1_left_shoulder_control_motors_stopped = True
            # check the buttonR1/buttonR2 status
            # to control intake
            if controller_1.buttonR1.pressing():
                launcher.spin(FORWARD)
                controller_1_right_shoulder_control_motors_stopped = False
            elif controller_1.buttonR2.pressing():
                launcher.spin(REVERSE)
                controller_1_right_shoulder_control_motors_stopped = False
            elif not controller_1_right_shoulder_control_motors_stopped:
                launcher.stop()
                # set the toggle so that we don't constantly tell the motor to stop when
                # the buttons are released
                controller_1_right_shoulder_control_motors_stopped = True
        # wait before repeating the process
        wait(20, MSEC)

# define variable for remote controller enable/disable
remote_control_code_enabled = True

rc_auto_loop_thread_controller_1 = Thread(rc_auto_loop_function_controller_1)

#endregion VEXcode Generated Robot Configuration

# ------------------------------------------
# 
# 	Project:      99719T V5 Robot
#	Authors:      Arav Jain & Aarav Chourasia
#	Created:      10/28/2025
#	Description:  Robot code of team Vector!
# 
# ------------------------------------------

# Library imports
from vex import *

# Begin project code

# Set to False to disable debug output on brain screen during competition
DEBUG_MODE = True

#region Motor groups for easy control
LeftMotors = MotorGroup(LeftFront, LeftMiddle, LeftBack)
RightMotors = MotorGroup(RightFront, RightMiddle, RightBack)
#endregion Motor groups for easy control

#region Basic drive functions
def drive_straight(speed, time):
    LeftMotors.spin(FORWARD, speed, PERCENT)
    RightMotors.spin(FORWARD, speed, PERCENT)
    wait(time, MSEC)
    LeftMotors.stop()
    RightMotors.stop()

def drive_reverse(speed, time):
    LeftMotors.spin(REVERSE, speed, PERCENT)
    RightMotors.spin(REVERSE, speed, PERCENT)
    wait(time, MSEC)
    LeftMotors.stop()
    RightMotors.stop()
#endregion Basic drive functions

#region Robot component initialization
LeftMotors.set_stopping(BRAKE)
RightMotors.set_stopping(BRAKE)
LeftMotors.set_max_torque(100, PERCENT)
RightMotors.set_max_torque(100, PERCENT)
intake.set_velocity(100, PERCENT)
launcher.set_velocity(100, PERCENT)

# Initialize pistons retracted
piston_wall.set(False)
piston_mid.set(False)
piston_descore.set(False)
#endregion Robot component initialization

#region Color detection functions
def has_blue():
    global cube_color
    brain.screen.clear_row(1)
    brain.screen.set_cursor(1, 1)
    vex_vision = vision_8.take_snapshot(vision_8__BLUECUBE)
    if vex_vision and len(vex_vision) > 0:
        brain.screen.print("Blue Cube")
        cube_color = "Blue"
        wait(400, MSEC)
    else:
        brain.screen.print("No Object found")
        cube_color = None
    return cube_color

def has_red():
    global cube_color
    brain.screen.clear_row(1)
    brain.screen.set_cursor(1, 1)
    vex_vision = vision_8.take_snapshot(vision_8__REDCUBE)
    if vex_vision and len(vex_vision) > 0:
        brain.screen.print("Red Cube")
        cube_color = "Red"
        wait(400, MSEC)
    else:
        brain.screen.print("No Cube found")
        cube_color = None
    return cube_color

def cube_color():
    if has_blue():
        return "Blue"
    elif has_red():
        return "Red"
    else:
        return None
#endregion Color detection functions

#region Pre-autonomous setup
def pre_auton():
    """Call this before autonomous to calibrate sensors."""
    brain.screen.clear_screen()
    brain.screen.set_cursor(1, 1)
    brain.screen.print("Calibrating inertial...")
    
    inertial_21.calibrate()
    while inertial_21.is_calibrating():
        wait(300, MSEC)
    
    brain.screen.clear_screen()
    brain.screen.set_cursor(1, 1)
    brain.screen.print("Calibration complete!")
    wait(500, MSEC)
#endregion Pre-autonomous setup

#region Inertial turning & PID
# Tracker for relative-turn API: absolute heading the robot is considered to face
turn_target_heading = 0.0


def _wrap_heading(angle):
    """Wrap angle to [0, 360) degrees."""
    while angle >= 360:
        angle -= 360
    while angle < 0:
        angle += 360
    return angle


def inertial_turn(target_heading, timeout_ms=3000):
    Kp = 0.25
    Ki = 0.0005
    Kd = 0.1

    tolerance = 2
    settling_tolerance = 5
    settling_time = 500
    max_speed = 40
    min_speed = 4

    integral = 0
    previous_error = 0
    settled_start = brain.timer.time(MSEC)
    start_time = brain.timer.time(MSEC)

    while True:
        if brain.timer.time(MSEC) - start_time > timeout_ms:
            if DEBUG_MODE:
                brain.screen.clear_screen()
                brain.screen.set_cursor(1, 1)
                brain.screen.print("Turn timed out!")
            break

        actual_heading = inertial_21.heading(DEGREES)
        error = target_heading - actual_heading

        if error > 180:
            error -= 360
        elif error < -180:
            error += 360

        if abs(error) <= tolerance:
            break

        p_term = Kp * error

        integral += error
        integral = max(min(integral, 100), -100)
        i_term = Ki * integral

        derivative = error - previous_error
        d_term = Kd * derivative

        motor_speed = p_term + i_term + d_term
        motor_speed = max(min(motor_speed, max_speed), -max_speed)
        if abs(motor_speed) < min_speed and abs(error) > tolerance:
            motor_speed = min_speed if motor_speed >= 0 else -min_speed

        LeftMotors.spin(FORWARD, motor_speed, PERCENT)
        RightMotors.spin(FORWARD, motor_speed, PERCENT)

        if DEBUG_MODE:
            brain.screen.clear_screen()
            brain.screen.set_cursor(1, 1)
            brain.screen.print("Error: %.2f" % error)
            brain.screen.set_cursor(2, 1)
            brain.screen.print("Heading: %.2f" % actual_heading)
            brain.screen.set_cursor(3, 1)
            brain.screen.print("Motor Speed: %.2f" % motor_speed)

        if abs(error) <= settling_tolerance:
            if brain.timer.time(MSEC) - settled_start >= settling_time:
                break
        else:
            settled_start = brain.timer.time(MSEC)

        previous_error = error
        wait(20, MSEC)

    LeftMotors.stop()
    RightMotors.stop()


def reset_turn_tracker():
    """Resync the heading tracker with the inertial sensor. Call after set_heading()."""
    global turn_target_heading
    turn_target_heading = inertial_21.heading(DEGREES)
    turn_target_heading = _wrap_heading(turn_target_heading)


def inertial_turn_relative(delta_heading, timeout_ms=3000):
    """Turn by a relative delta (e.g., 90 for right 90, -45 for left 45). PID uses absolute targets internally."""
    global turn_target_heading
    turn_target_heading = _wrap_heading(turn_target_heading + delta_heading)
    inertial_turn(turn_target_heading, timeout_ms)
    turn_target_heading = inertial_21.heading(DEGREES)
    turn_target_heading = _wrap_heading(turn_target_heading)
#endregion Inertial turning & PID

#region Driver control code
def driver_control():
    piston_wall.set(False)
    while True:
        # Tank drive: left stick Y (Axis3), right stick Y (Axis2)
        left_power = controller_1.axis2.position()
        right_power = controller_1.axis3.position()

        LeftMotors.spin(FORWARD, -left_power, PERCENT)
        RightMotors.spin(FORWARD, right_power, PERCENT)
    
        # Pistons: Up/X extend (true), Down/Y retract (false)
        if controller_1.buttonUp.pressing():
            piston_wall.set(False)

        if controller_1.buttonX.pressing():
            piston_mid.set(True)

        if controller_1.buttonDown.pressing():
            piston_wall.set(True)
        
        if controller_1.buttonY.pressing():
            piston_mid.set(False)
        
        if controller_1.buttonRight.pressing():
            piston_descore.set(True)
        
        if controller_1.buttonLeft.pressing():
            piston_descore.set(False)

        wait(20, MSEC)
#endregion User control code

#region Autonomous code
def autonomous():
    pre_auton()
    inertial_21.set_heading(0, DEGREES)
    reset_turn_tracker()
    intake.spin(FORWARD)
    drive_straight(70, 1500)
    inertial_turn_relative(-25, 5000)
    wait(1000, MSEC)
    intake.stop()
    drive_reverse(70, 2000)
    inertial_turn_relative(90, 5000)
    drive_straight(70, 2000)
    inertial_turn_relative(90, 5000)
    drive_reverse(70, 2000)
    laucher.spin(FORWARD)
    wait(5000, MSEC)
    launcher.stop()
    drive_straight(70, 3500)
    intake.spin(FORWARD)
    wait(5000, MSEC)
    intake.stop()
    drive_reverse(70, 3500)
    launcher.spin(FORWARD)
    wait(5000, MSEC)
    launcher.stop()
#endregion Autonomous code

#region Skills autonomous code (TBC)
def skills_auton():
    pre_auton()
    autonomous()
#endregion Skills autonomous code

# Competition instance
competition = Competition(driver_control, autonomous)
