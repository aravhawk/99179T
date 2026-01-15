#region VEXcode Generated Robot Configuration
from vex import *
import urandom
import math

# Brain should be defined by default
brain=Brain()

# Robot configuration code
LeftFront = Motor(Ports.PORT1, GearSetting.RATIO_18_1, False)
LeftMiddle = Motor(Ports.PORT2, GearSetting.RATIO_18_1, False)
LeftBack = Motor(Ports.PORT4, GearSetting.RATIO_18_1, False)
RightFront = Motor(Ports.PORT11, GearSetting.RATIO_18_1, False)
RightMiddle = Motor(Ports.PORT14, GearSetting.RATIO_18_1, False)
RightBack = Motor(Ports.PORT18, GearSetting.RATIO_18_1, False)
inertial_21 = Inertial(Ports.PORT21)
# vex-vision-config:begin
vision_8 = Vision(Ports.PORT8, 50)
# vex-vision-config:end
intake = Motor(Ports.PORT7, GearSetting.RATIO_18_1, False)
launcher = Motor(Ports.PORT19, GearSetting.RATIO_18_1, False)
piston_wall = DigitalOut(brain.three_wire_port.e)
piston_loader = DigitalOut(brain.three_wire_port.h)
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
#	Authors:       Arav Jain & Aarav Chourasia
#	Created:      10/28/2025
#	Description:  Robot code of team Vector!
# 
# ------------------------------------------

# Library imports
from vex import *

# Begin project code

#region Motor groups for easy control
LeftMotors = MotorGroup(LeftFront, LeftMiddle, LeftBack)
RightMotors = MotorGroup(RightFront, RightMiddle, RightBack)
AllMotors = MotorGroup(LeftFront, LeftMiddle, LeftBack, RightFront, RightMiddle, RightBack)
#endregion Motor groups for easy control

#region Robot component initialization
LeftMotors.set_stopping(BRAKE)
RightMotors.set_stopping(BRAKE)
LeftMotors.set_max_torque(100, PERCENT)
RightMotors.set_max_torque(100, PERCENT)
LeftMotors.set_velocity(100, PERCENT)
RightMotors.set_velocity(100, PERCENT)

# Initialize pistons retracted
piston_blocker.set(False)
piston_pusher.set(False)
#endregion Robot component initialization

#region Color detection functions - looped in autonomous
def has_blue():
    global cube_color
    brain.screen.clear_row(1)
    brain.screen.set_cursor(1, 1)
    vex_vision = vision_4.take_snapshot(vision_4__BLUECUBE)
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
    vex_vision = vision_4.take_snapshot(vision_4__REDCUBE)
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

#region Inertial turning & PID (TBC)
def inertial_turn(target_heading):
    pass
#endregion Inertial turning & PID

#region User control code
def user_control():
    while True:
        # Tank drive: left stick Y (Axis3), right stick Y (Axis2)
        left_power = controller_1.axis3.position()
        right_power = controller_1.axis2.position()
        
        LeftMotors.spin(FORWARD, left_power, PERCENT)
        RightMotors.spin(FORWARD, right_power, PERCENT)

        # Pistons: Up/X extend (true), Down/Y retract (false)
        if controller_1.buttonUp.pressing():
            piston_wall.set(True)

        if controller_1.buttonX.pressing():
            piston_loader.set(True)

        if controller_1.buttonDown.pressing():
            piston_wall.set(False)
        
        if controller_1.buttonY.pressing():
            piston_loader.set(False)

        wait(20, MSEC)
#endregion User control code

#region Autonomous code (TBC)
def autonomous():
    pass
#endregion Autonomous period code

# Competition instance
comp = Competition(user_control, autonomous)
