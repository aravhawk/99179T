#region VEXcode Generated Robot Configuration
from vex import *
import urandom
import math

# Brain should be defined by default
brain=Brain()

# Robot configuration code
left_motor_a = Motor(Ports.PORT6, GearSetting.RATIO_18_1, False)
left_motor_b = Motor(Ports.PORT7, GearSetting.RATIO_18_1, False)
left_drive_smart = MotorGroup(left_motor_a, left_motor_b)
right_motor_a = Motor(Ports.PORT8, GearSetting.RATIO_18_1, True)
right_motor_b = Motor(Ports.PORT9, GearSetting.RATIO_18_1, True)
right_drive_smart = MotorGroup(right_motor_a, right_motor_b)
drivetrain_inertial = Inertial(Ports.PORT10)
drivetrain = SmartDrive(left_drive_smart, right_drive_smart, drivetrain_inertial, 319.19, 320, 40, MM, 0.5)
intake = Motor(Ports.PORT1, GearSetting.RATIO_18_1, False)
arm = Motor(Ports.PORT2, GearSetting.RATIO_18_1, False)
launcher = Motor(Ports.PORT3, GearSetting.RATIO_18_1, False)
# vex-vision-config:begin
vision_4__BLUECUBE = Signature(1, -4395, -3623, -4009,6963, 7791, 7377,1.6, 0)
vision_4__REDCUBE = Signature(2, 9021, 10837, 9929,-1605, -861, -1233,5, 0)
vision_4 = Vision(Ports.PORT4, 50, vision_4__BLUECUBE, vision_4__REDCUBE)
# vex-vision-config:end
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

vexcode_initial_drivetrain_calibration_completed = False
def calibrate_drivetrain():
    # Calibrate the Drivetrain Inertial
    global vexcode_initial_drivetrain_calibration_completed
    sleep(200, MSEC)
    brain.screen.print("Calibrating")
    brain.screen.next_row()
    brain.screen.print("Inertial")
    drivetrain_inertial.calibrate()
    while drivetrain_inertial.is_calibrating():
        sleep(25, MSEC)
    vexcode_initial_drivetrain_calibration_completed = True
    brain.screen.clear_screen()
    brain.screen.set_cursor(1, 1)


# Calibrate the Drivetrain
calibrate_drivetrain()


def play_vexcode_sound(sound_name):
    # Helper to make playing sounds from the V5 in VEXcode easier and
    # keeps the code cleaner by making it clear what is happening.
    print("VEXPlaySound:" + sound_name)
    wait(5, MSEC)

# add a small delay to make sure we don't print in the middle of the REPL header
wait(200, MSEC)
# clear the console to make sure we don't have the REPL in the console
print("\033[2J")

#endregion VEXcode Generated Robot Configuration

# ------------------------------------------
# 
# 	Project:      99719T V5 Robot
#	Author:       Arav Jain
#	Created:      10/28/2025
#	Description:  The top team's robot code!
# 
# ------------------------------------------

# Library imports
from vex import *

# Begin project code

#region Standard motor config
leftFront = Motor(Ports.PORT6, GearSetting.RATIO_18_1, False)
leftBack = Motor(Ports.PORT7, GearSetting.RATIO_18_1, False)
left_drive_smart = MotorGroup(leftFront, leftBack)
rightFront = Motor(Ports.PORT8, GearSetting.RATIO_18_1, True)
rightBack = Motor(Ports.PORT9, GearSetting.RATIO_18_1, True)
right_drive_smart = MotorGroup(rightFront, rightBack)
drivetrain_inertial = Inertial(Ports.PORT10)
drivetrain = SmartDrive(left_drive_smart, right_drive_smart, drivetrain_inertial, 319.19, 320, 40, MM, 0.5)
intake = Motor(Ports.PORT1, GearSetting.RATIO_18_1, False)
arm = Motor(Ports.PORT2, GearSetting.RATIO_18_1, False)
launcher = Motor(Ports.PORT3, GearSetting.RATIO_18_1, False)
#endregion Standard motor config

#region Motor groups for quick access
AllMotors = MotorGroup(rightFront, rightBack, leftFront, leftBack)
FrontMotors = MotorGroup(rightFront, leftFront)
BackMotors = MotorGroup(rightBack, leftBack)
RightMotors = MotorGroup(rightFront, rightBack)
LeftMotors = MotorGroup(leftFront, leftBack)
#endregion Motor groups for easy control / quick access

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

#region Button mapping
controller_1.buttonL1.pressed(arm.spin_for(FORWARD, 100, DEGREES))
controller_1.buttonL2.pressed(arm.spin_for(REVERSE, 100, DEGREES))
controller_1.buttonR1.pressed(intake.spin_for(FORWARD, 100, DEGREES))
controller_1.buttonR2.pressed(intake.spin_for(REVERSE, 100, DEGREES))
controller_1.buttonX.pressed(launcher.spin_for(FORWARD, 100, DEGREES))
controller_1.buttonA.pressed(launcher.spin_for(REVERSE, 100, DEGREES))
#endregion Button mapping

#region Joystick mapping (TBC)
pass
#endregion Joystick mapping

#region Inertial turning & PID (TBC)
pass
#endregion Inertial turning & PID

#region User control code (TBC)
def user_control():
    pass
#endregion User control code

#region Autonomous code (TBC)
def autonomous():
    pass
#endregion Autonomous period code

# Competition instance
comp = Competition(user_control, autonomous)
