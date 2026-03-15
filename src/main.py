#region VEXcode Generated Robot Configuration
from vex import *
import urandom
import math

# Brain should be defined by default
brain = Brain()

# Robot configuration code
LeftFront = Motor(Ports.PORT1, GearSetting.RATIO_18_1, False)
LeftMiddle = Motor(Ports.PORT4, GearSetting.RATIO_18_1, False)
LeftBack = Motor(Ports.PORT7, GearSetting.RATIO_18_1, True)
RightFront = Motor(Ports.PORT13, GearSetting.RATIO_18_1, True)
RightMiddle = Motor(Ports.PORT20, GearSetting.RATIO_18_1, False)
RightBack = Motor(Ports.PORT14, GearSetting.RATIO_18_1, True)
inertial_21 = Inertial(Ports.PORT21)
launcher = Motor(Ports.PORT18, GearSetting.RATIO_6_1, False)
intake = Motor(Ports.PORT10, GearSetting.RATIO_6_1, False)
piston_wall = DigitalOut(brain.three_wire_port.h)
piston_mid = DigitalOut(brain.three_wire_port.f)
piston_descore = DigitalOut(brain.three_wire_port.e)
controller_1 = Controller(PRIMARY)

# wait for rotation sensor to fully initialize
wait(30, MSEC)

# Make random actually random
def initializeRandomSeed():
    wait(100, MSEC)
    random = (
        brain.battery.voltage(MV)
        + brain.battery.current(CurrentUnits.AMP) * 100
        + brain.timer.system_high_res()
    )
    urandom.seed(int(random))

# Set random seed
initializeRandomSeed()

def play_vexcode_sound(sound_name):
    print("VEXPlaySound:" + sound_name)
    wait(5, MSEC)

wait(200, MSEC)
print("\033[2J")

controller_1_left_shoulder_control_motors_stopped = True
controller_1_right_shoulder_control_motors_stopped = True

def rc_auto_loop_function_controller_1():
    global controller_1_left_shoulder_control_motors_stopped
    global controller_1_right_shoulder_control_motors_stopped
    global remote_control_code_enabled

    while True:
        if remote_control_code_enabled:
            # Intake
            if controller_1.buttonL1.pressing():
                intake.spin(FORWARD)
                controller_1_left_shoulder_control_motors_stopped = False
            elif controller_1.buttonL2.pressing():
                intake.spin(REVERSE)
                controller_1_left_shoulder_control_motors_stopped = False
            elif not controller_1_left_shoulder_control_motors_stopped:
                intake.stop()
                controller_1_left_shoulder_control_motors_stopped = True

            # Launcher
            if controller_1.buttonR1.pressing():
                launcher.spin(FORWARD)
                controller_1_right_shoulder_control_motors_stopped = False
            elif controller_1.buttonR2.pressing():
                launcher.spin(REVERSE)
                controller_1_right_shoulder_control_motors_stopped = False
            elif not controller_1_right_shoulder_control_motors_stopped:
                launcher.stop()
                controller_1_right_shoulder_control_motors_stopped = True

        wait(20, MSEC)

remote_control_code_enabled = True
rc_auto_loop_thread_controller_1 = Thread(rc_auto_loop_function_controller_1)

#endregion VEXcode Generated Robot Configuration

# ------------------------------------------
#
#   Project:      99719T V5 Robot
#   Authors:      Arav Jain & Aarav Chourasia
#   Created:      10/28/2025
#   Description:  Robot code of team Vector!
#
# ------------------------------------------

DEBUG_MODE = False

# Turn tuning
TURN_KP = 0.30
TURN_KI = 0.005
TURN_KD = 0.04

TURN_TIMEOUT_MS = 3000
TURN_MAX_SPEED = 28
TURN_APPROACH_MAX_SPEED = 10
TURN_FINE_MAX_SPEED = 6
TURN_COARSE_MIN_SPEED = 4

TURN_FINAL_TOLERANCE = 1.0
TURN_SETTLE_TIME_MS = 200
TURN_SETTLE_RATE_DPS = 3

#region Motor groups for easy control
LeftMotors = MotorGroup(LeftFront, LeftMiddle, LeftBack)
RightMotors = MotorGroup(RightFront, RightMiddle, RightBack)
#endregion

#region Helpers
def clamp(value, minimum, maximum):
    if value < minimum:
        return minimum
    if value > maximum:
        return maximum
    return value
#endregion

#region Basic drive functions
def drive_straight(speed, time_ms):
    LeftMotors.spin(FORWARD, speed, PERCENT)
    RightMotors.spin(FORWARD, speed, PERCENT)
    wait(time_ms, MSEC)
    LeftMotors.stop()
    RightMotors.stop()

def drive_reverse(speed, time_ms):
    LeftMotors.spin(REVERSE, speed, PERCENT)
    RightMotors.spin(REVERSE, speed, PERCENT)
    wait(time_ms, MSEC)
    LeftMotors.stop()
    RightMotors.stop()
#endregion

#region Robot component initialization
LeftMotors.set_stopping(BRAKE)
RightMotors.set_stopping(BRAKE)
LeftMotors.set_max_torque(100, PERCENT)
RightMotors.set_max_torque(100, PERCENT)

intake.set_velocity(100, PERCENT)
launcher.set_velocity(90, PERCENT)

piston_wall.set(False)
piston_mid.set(False)
piston_descore.set(False)
#endregion

#region Pre-autonomous setup
def pre_auton():
    brain.screen.clear_screen()
    brain.screen.set_cursor(1, 1)
    brain.screen.print("Calibrating inertial...")

    inertial_21.calibrate()
    while inertial_21.is_calibrating():
        wait(300, MSEC)

    inertial_21.set_heading(0, DEGREES)

    brain.screen.clear_screen()
    brain.screen.set_cursor(1, 1)
    brain.screen.print("Calibration complete!")
    wait(500, MSEC)
#endregion

#region Inertial turning
def _wrap_heading(angle):
    while angle >= 360:
        angle -= 360
    while angle < 0:
        angle += 360
    return angle

def _heading_error(target, actual):
    error = target - actual
    while error > 180:
        error -= 360
    while error < -180:
        error += 360
    return error

def inertial_turn(target_heading, timeout_ms=TURN_TIMEOUT_MS):
    start_time = brain.timer.time(MSEC)
    settled_start = -1
    last_debug_time = 0
    integral = 0

    while True:
        now = brain.timer.time(MSEC)

        if now - start_time > timeout_ms:
            if DEBUG_MODE:
                brain.screen.clear_screen()
                brain.screen.set_cursor(1, 1)
                brain.screen.print("Turn timed out!")
            break

        actual_heading = inertial_21.heading(DEGREES)
        error = _heading_error(target_heading, actual_heading)

        # Use gyro rate directly — no lag, no filtering needed
        turn_rate = inertial_21.gyro_rate(AxisType.ZAXIS, DPS)

        # Settle check
        if abs(error) <= TURN_FINAL_TOLERANCE and abs(turn_rate) <= TURN_SETTLE_RATE_DPS:
            if settled_start == -1:
                settled_start = now
            elif now - settled_start >= TURN_SETTLE_TIME_MS:
                break
        else:
            settled_start = -1

        # Accumulate integral only when close to avoid windup
        if abs(error) < 15:
            integral += error
        else:
            integral = 0

        # PID with gyro-rate damping
        motor_speed = (TURN_KP * error) + (TURN_KI * integral) - (TURN_KD * turn_rate)

        # Graduated speed cap — 3 tiers instead of 2
        if abs(error) > 30:
            speed_cap = TURN_MAX_SPEED
        elif abs(error) > 10:
            speed_cap = TURN_APPROACH_MAX_SPEED
        else:
            speed_cap = TURN_FINE_MAX_SPEED

        motor_speed = clamp(motor_speed, -speed_cap, speed_cap)

        # Minimum speed only when far out
        if abs(error) > 20 and abs(motor_speed) < TURN_COARSE_MIN_SPEED:
            motor_speed = TURN_COARSE_MIN_SPEED if motor_speed >= 0 else -TURN_COARSE_MIN_SPEED

        LeftMotors.spin(FORWARD, -motor_speed, PERCENT)
        RightMotors.spin(FORWARD, motor_speed, PERCENT)

        if DEBUG_MODE and now - last_debug_time >= 100:
            brain.screen.clear_screen()
            brain.screen.set_cursor(1, 1)
            brain.screen.print("Target: %.2f" % target_heading)
            brain.screen.set_cursor(2, 1)
            brain.screen.print("Hdg: %.2f  Err: %.2f" % (actual_heading, error))
            brain.screen.set_cursor(3, 1)
            brain.screen.print("Rate: %.2f" % turn_rate)
            brain.screen.set_cursor(4, 1)
            brain.screen.print("Cmd: %.2f" % motor_speed)
            last_debug_time = now

        wait(20, MSEC)

    LeftMotors.stop()
    RightMotors.stop()
    wait(50, MSEC)

def inertial_turn_relative(delta_heading, timeout_ms=TURN_TIMEOUT_MS):
    target_heading = _wrap_heading(inertial_21.heading(DEGREES) + delta_heading)
    inertial_turn(target_heading, timeout_ms)
#endregion

#region Driver control code
def driver_control():
    while True:
        throttle = controller_1.axis3.position()
        turn = -controller_1.axis1.position()

        left_power = clamp(throttle + turn, -100, 100)
        right_power = clamp(throttle - turn, -100, 100)

        LeftMotors.spin(FORWARD, left_power, PERCENT)
        RightMotors.spin(FORWARD, right_power, PERCENT)

        if controller_1.buttonUp.pressing():
            piston_mid.set(False)

        if controller_1.buttonDown.pressing():
            piston_mid.set(True)

        if controller_1.buttonX.pressing():
            piston_wall.set(True)

        if controller_1.buttonY.pressing():
            piston_wall.set(False)

        if controller_1.buttonRight.pressing():
            piston_descore.set(True)

        if controller_1.buttonLeft.pressing():
            piston_descore.set(False)

        wait(20, MSEC)
#endregion

#region Autonomous code
def left_auton():
    # INITIALIZATION CONFIG - DO NOT MODIFY
    inertial_21.set_heading(0, DEGREES)
    wait(100, MSEC)

    # 1st loader to left long goal
    drive_straight(60, 1292)
    wait(500, MSEC)
    inertial_turn(-90)
    piston_wall.set(True)
    intake.set_velocity(100, PERCENT)
    intake.spin(FORWARD)
    wait(500, MSEC)
    drive_straight(70, 840)
    wait(200, MSEC)
    drive_reverse(70, 150)
    wait(150, MSEC)
    drive_straight(100, 120)
    wait(2500, MSEC)
    drive_reverse(60, 400)
    piston_wall.set(False)
    drive_reverse(60, 400)
    inertial_turn(-90)
    drive_reverse(80, 400)
    intake.set_velocity(70, PERCENT)
    launcher.set_velocity(65, PERCENT)
    launcher.spin(REVERSE)
    wait(3500, MSEC)
    launcher.stop()
    drive_straight(100, 300)
    wait(300, MSEC)
    drive_reverse(100, 350)

    # Travel to near-right
    drive_straight(70, 400)
    inertial_turn(180)
    drive_straight(80, 2420)

    # 2nd loader to right long goal
    inertial_turn(270)
    piston_wall.set(True)
    intake.set_velocity(100, PERCENT)
    intake.spin(FORWARD)
    wait(500, MSEC)
    drive_straight(70, 852)
    wait(200, MSEC)
    drive_reverse(70, 150)
    wait(150, MSEC)
    drive_straight(100, 140)
    wait(2500, MSEC)
    drive_reverse(60, 400)
    piston_wall.set(False)
    drive_reverse(60, 400)
    inertial_turn(270)
    drive_reverse(80, 400)
    intake.set_velocity(70, PERCENT)
    launcher.set_velocity(65, PERCENT)
    launcher.spin(REVERSE)
    wait(3500, MSEC)
    launcher.stop()

def right_auton():
    # INITIALIZATION CONFIG - DO NOT MODIFY
    inertial_21.set_heading(0, DEGREES)
    wait(100, MSEC)

    # 1st loader to right long goal
    drive_straight(60, 1292)
    wait(500, MSEC)
    inertial_turn(90)
    piston_wall.set(True)
    intake.set_velocity(100, PERCENT)
    intake.spin(FORWARD)
    wait(500, MSEC)
    drive_straight(70, 840)
    wait(200, MSEC)
    drive_reverse(70, 150)
    wait(150, MSEC)
    drive_straight(100, 120)
    wait(2500, MSEC)
    drive_reverse(60, 400)
    piston_wall.set(False)
    drive_reverse(60, 400)
    inertial_turn(90)
    drive_reverse(80, 400)
    intake.set_velocity(70, PERCENT)
    launcher.set_velocity(65, PERCENT)
    launcher.spin(REVERSE)
    wait(3500, MSEC)
    launcher.stop()
    drive_straight(100, 300)
    wait(300, MSEC)
    drive_reverse(100, 350)

    # Travel to near-right
    drive_straight(70, 400)
    inertial_turn(0)
    drive_straight(80, 2420)

    # 2nd loader to right long goal
    inertial_turn(90)
    piston_wall.set(True)
    intake.set_velocity(100, PERCENT)
    intake.spin(FORWARD)
    wait(500, MSEC)
    drive_straight(70, 852)
    wait(200, MSEC)
    drive_reverse(70, 150)
    wait(150, MSEC)
    drive_straight(100, 140)
    wait(2500, MSEC)
    drive_reverse(60, 400)
    piston_wall.set(False)
    drive_reverse(60, 400)
    inertial_turn(90)
    drive_reverse(80, 400)
    intake.set_velocity(70, PERCENT)
    launcher.set_velocity(65, PERCENT)
    launcher.spin(REVERSE)
    wait(3500, MSEC)
    launcher.stop()

def skills_auton():
    # INITIALIZATION CONFIG - DO NOT MODIFY
    inertial_21.set_heading(0, DEGREES)
    wait(100, MSEC)

    # 1st loader to left long goal
    drive_straight(60, 1292)
    wait(500, MSEC)
    inertial_turn(-90)
    piston_wall.set(True)
    intake.set_velocity(100, PERCENT)
    intake.spin(FORWARD)
    wait(500, MSEC)
    drive_straight(70, 840)
    wait(200, MSEC)
    drive_reverse(70, 150)
    wait(150, MSEC)
    drive_straight(100, 120)
    wait(2500, MSEC)
    drive_reverse(60, 400)
    piston_wall.set(False)
    drive_reverse(60, 400)
    inertial_turn(-90)
    drive_reverse(80, 400)
    intake.set_velocity(70, PERCENT)
    launcher.set_velocity(65, PERCENT)
    launcher.spin(REVERSE)
    wait(3500, MSEC)
    launcher.stop()
    drive_straight(100, 300)
    wait(300, MSEC)
    drive_reverse(100, 350)

    # Travel to far-left
    piston_descore.set(True)
    drive_straight(70, 500)
    wait(250, MSEC)
    inertial_turn(15)
    drive_straight(70, 525)
    wait(250, MSEC)
    inertial_turn(80)
    drive_straight(80, 1500)
    inertial_turn(90)
    drive_straight(80, 350)
    inertial_turn(90)
    drive_straight(80, 175)
    inertial_turn(90)
    drive_straight(80, 175)

    # 2nd loader to left long goal
    inertial_turn(180)
    drive_straight(70, 368)
    inertial_turn(90)
    piston_wall.set(True)
    intake.set_velocity(100, PERCENT)
    intake.spin(FORWARD)
    wait(500, MSEC)
    drive_straight(70, 835)
    wait(200, MSEC)
    drive_reverse(70, 150)
    wait(150, MSEC)
    drive_straight(100, 140)
    wait(2500, MSEC)
    drive_reverse(60, 400)
    piston_wall.set(False)
    drive_reverse(60, 400)
    inertial_turn(90)
    drive_reverse(80, 400)
    intake.set_velocity(70, PERCENT)
    launcher.set_velocity(65, PERCENT)
    launcher.spin(REVERSE)
    wait(3500, MSEC)
    launcher.stop()
    
    # Travel to far-right
    drive_straight(70, 400)
    inertial_turn(180)
    drive_straight(80, 2500)

    # 3rd loader to right long goal
    inertial_turn(90)
    piston_wall.set(True)
    intake.set_velocity(100, PERCENT)
    intake.spin(FORWARD)
    wait(500, MSEC)
    drive_straight(70, 860)
    wait(200, MSEC)
    drive_reverse(70, 150)
    wait(150, MSEC)
    drive_straight(100, 140)
    wait(2500, MSEC)
    drive_reverse(60, 400)
    piston_wall.set(False)
    drive_reverse(60, 400)
    inertial_turn(90)
    drive_reverse(80, 400)
    intake.set_velocity(70, PERCENT)
    launcher.set_velocity(65, PERCENT)
    launcher.spin(REVERSE)
    wait(3500, MSEC)
    launcher.stop()

    """
    # Travel to near-right
    drive_straight(70, 500)
    wait(250, MSEC)
    inertial_turn(195)
    drive_straight(70, 525)
    wait(250, MSEC)
    inertial_turn(260)
    drive_straight(80, 2200)

    # 4th loader to right long goal
    inertial_turn(0)
    drive_straight(70, 365)
    inertial_turn(270)
    piston_wall.set(True)
    intake.set_velocity(100, PERCENT)
    intake.spin(FORWARD)
    wait(500, MSEC)
    drive_straight(70, 835)
    wait(200, MSEC)
    drive_reverse(70, 150)
    wait(150, MSEC)
    drive_straight(100, 140)
    wait(2500, MSEC)
    drive_reverse(60, 400)
    piston_wall.set(False)
    drive_reverse(60, 400)
    inertial_turn(270)
    drive_reverse(80, 400)
    intake.set_velocity(70, PERCENT)
    launcher.set_velocity(65, PERCENT)
    launcher.spin(REVERSE)
    wait(3500, MSEC)
    launcher.stop()

    # Park
    drive_straight(70, 500)
    wait(250, MSEC)
    inertial_turn(0)
    drive_straight(70, 1200)
    inertial_turn(-90)
    drive_reverse(70, 600)
    drive_straight(100, 1500)
    """
#endregion

# Competition instance
competition = Competition(driver_control, skills_auton)

# Run calibration once on startup while robot is stationary
pre_auton()
