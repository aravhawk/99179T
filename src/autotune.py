#region VEXcode Generated Robot Configuration
from vex import *

# Brain should be defined by default
brain = Brain()

# Robot configuration code
LeftFront = Motor(Ports.PORT1, GearSetting.RATIO_18_1, False)
LeftMiddle = Motor(Ports.PORT2, GearSetting.RATIO_18_1, False)
LeftBack = Motor(Ports.PORT4, GearSetting.RATIO_18_1, False)
RightFront = Motor(Ports.PORT11, GearSetting.RATIO_18_1, False)
RightMiddle = Motor(Ports.PORT14, GearSetting.RATIO_18_1, False)
RightBack = Motor(Ports.PORT18, GearSetting.RATIO_18_1, False)
inertial_21 = Inertial(Ports.PORT21)

# wait for inertial sensor to fully initialize
wait(30, MSEC)

#endregion VEXcode Generated Robot Configuration

# PID auto-tuning only

# Set to False to disable debug output on brain screen during tuning
DEBUG_MODE = True

# Default PID values for inertial turns (auto-tune updates these)
TURN_KP = 0.5
TURN_KI = 0.0
TURN_KD = 0.1

# Auto-tune settings (safe defaults)
AUTO_TUNE_TARGET_HEADING = 90
AUTO_TUNE_MAX_ITERS = 20
AUTO_TUNE_TRIALS = 2
AUTO_TUNE_TIMEOUT_MS = 2500
AUTO_TUNE_TOLERANCE = 2
AUTO_TUNE_SETTLE_TOLERANCE = 5
AUTO_TUNE_SETTLE_TIME_MS = 400
AUTO_TUNE_MAX_SPEED = 55
AUTO_TUNE_MIN_SPEED = 6

# Motor groups for easy control
LeftMotors = MotorGroup(LeftFront, LeftMiddle, LeftBack)
RightMotors = MotorGroup(RightFront, RightMiddle, RightBack)

# Robot component initialization
LeftMotors.set_stopping(BRAKE)
RightMotors.set_stopping(BRAKE)
LeftMotors.set_max_torque(100, PERCENT)
RightMotors.set_max_torque(100, PERCENT)
LeftMotors.set_velocity(100, PERCENT)
RightMotors.set_velocity(100, PERCENT)

# Pre-autonomous setup

def pre_auton():
    """Call this before tuning to calibrate sensors."""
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

# Inertial turning & PID

def _clamp(value, min_value, max_value):
    return max(min(value, max_value), min_value)


def _normalize_angle_error(error):
    if error > 180:
        error -= 360
    elif error < -180:
        error += 360
    return error


def inertial_turn(
    target_heading,
    timeout_ms=3000,
    Kp=None,
    Ki=None,
    Kd=None,
    tolerance=2,
    settling_tolerance=5,
    settling_time=500,
    max_speed=70,
    min_speed=5,
    show_debug=None,
    return_metrics=False
):
    # PID constants (auto-tune updates these)
    if Kp is None:
        Kp = TURN_KP
    if Ki is None:
        Ki = TURN_KI
    if Kd is None:
        Kd = TURN_KD
    if show_debug is None:
        show_debug = DEBUG_MODE

    integral = 0
    previous_error = 0
    settled_start = brain.timer.time(MSEC)
    start_time = brain.timer.time(MSEC)
    abs_error_sum = 0
    max_overshoot = 0
    crossed_target = False
    initial_sign = None
    settled = False
    timed_out = False

    while True:
        if brain.timer.time(MSEC) - start_time > timeout_ms:
            timed_out = True
            if show_debug:
                brain.screen.clear_screen()
                brain.screen.set_cursor(1, 1)
                brain.screen.print("Turn timed out!")
            break

        actual_heading = inertial_21.heading(DEGREES)
        error = target_heading - actual_heading
        error = _normalize_angle_error(error)

        if initial_sign is None and error != 0:
            initial_sign = 1 if error > 0 else -1
        if initial_sign is not None and initial_sign * error < 0:
            crossed_target = True
        if crossed_target:
            max_overshoot = max(max_overshoot, abs(error))

        abs_error_sum += abs(error)

        if abs(error) <= tolerance:
            settled = True
            break

        # PID calculation
        p_term = Kp * error

        integral += error
        integral = _clamp(integral, -100, 100)
        i_term = Ki * integral

        derivative = error - previous_error
        d_term = Kd * derivative

        motor_speed = p_term + i_term + d_term
        motor_speed = _clamp(motor_speed, -max_speed, max_speed)
        if abs(motor_speed) < min_speed and abs(error) > tolerance:
            motor_speed = min_speed if motor_speed >= 0 else -min_speed

        LeftMotors.spin(FORWARD, motor_speed, PERCENT)
        RightMotors.spin(FORWARD, -motor_speed, PERCENT)

        if show_debug:
            brain.screen.clear_screen()
            brain.screen.set_cursor(1, 1)
            brain.screen.print("Error: %.2f" % error)
            brain.screen.set_cursor(2, 1)
            brain.screen.print("Heading: %.2f" % actual_heading)
            brain.screen.set_cursor(3, 1)
            brain.screen.print("Motor: %.2f" % motor_speed)

        # Settling check
        if abs(error) <= settling_tolerance:
            if brain.timer.time(MSEC) - settled_start >= settling_time:
                settled = True
                break
        else:
            settled_start = brain.timer.time(MSEC)

        previous_error = error
        wait(20, MSEC)

    LeftMotors.stop()
    RightMotors.stop()

    if return_metrics:
        elapsed_ms = brain.timer.time(MSEC) - start_time
        return (elapsed_ms, abs_error_sum, max_overshoot, settled, timed_out)


def _turn_cost(metrics):
    elapsed_ms, abs_error_sum, max_overshoot, settled, timed_out = metrics
    cost = abs_error_sum + (elapsed_ms * 0.1) + (max_overshoot * 15)
    if timed_out or not settled:
        cost += 5000
    return cost


def _evaluate_pid_set(
    target_heading,
    Kp,
    Ki,
    Kd,
    trials,
    timeout_ms,
    tolerance,
    settling_tolerance,
    settling_time,
    max_speed,
    min_speed
):
    total_cost = 0
    for trial in range(trials):
        inertial_21.set_heading(0, DEGREES)
        wait(80, MSEC)
        if trial % 2 == 0:
            heading = target_heading
        else:
            heading = (360 - target_heading) % 360
        metrics = inertial_turn(
            heading,
            timeout_ms=timeout_ms,
            Kp=Kp,
            Ki=Ki,
            Kd=Kd,
            tolerance=tolerance,
            settling_tolerance=settling_tolerance,
            settling_time=settling_time,
            max_speed=max_speed,
            min_speed=min_speed,
            show_debug=False,
            return_metrics=True
        )
        total_cost += _turn_cost(metrics)
        wait(200, MSEC)
    return total_cost / trials


def auto_tune_inertial_pid(
    target_heading=AUTO_TUNE_TARGET_HEADING,
    max_iters=AUTO_TUNE_MAX_ITERS,
    trials=AUTO_TUNE_TRIALS,
    timeout_ms=AUTO_TUNE_TIMEOUT_MS,
    tolerance=AUTO_TUNE_TOLERANCE,
    settling_tolerance=AUTO_TUNE_SETTLE_TOLERANCE,
    settling_time=AUTO_TUNE_SETTLE_TIME_MS,
    max_speed=AUTO_TUNE_MAX_SPEED,
    min_speed=AUTO_TUNE_MIN_SPEED
):
    global TURN_KP, TURN_KI, TURN_KD

    if inertial_21.is_calibrating():
        while inertial_21.is_calibrating():
            wait(100, MSEC)

    p = [TURN_KP, TURN_KI, TURN_KD]
    dp = [
        max(0.1, abs(p[0]) * 0.5),
        max(0.0005, abs(p[1]) * 0.5),
        max(0.05, abs(p[2]) * 0.5)
    ]

    best_err = _evaluate_pid_set(
        target_heading,
        p[0],
        p[1],
        p[2],
        trials,
        timeout_ms,
        tolerance,
        settling_tolerance,
        settling_time,
        max_speed,
        min_speed
    )

    iteration = 0
    while sum(dp) > 0.001 and iteration < max_iters:
        for i in range(3):
            p[i] += dp[i]
            p[i] = max(p[i], 0)
            err = _evaluate_pid_set(
                target_heading,
                p[0],
                p[1],
                p[2],
                trials,
                timeout_ms,
                tolerance,
                settling_tolerance,
                settling_time,
                max_speed,
                min_speed
            )
            if err < best_err:
                best_err = err
                dp[i] *= 1.1
            else:
                p[i] -= 2 * dp[i]
                p[i] = max(p[i], 0)
                err = _evaluate_pid_set(
                    target_heading,
                    p[0],
                    p[1],
                    p[2],
                    trials,
                    timeout_ms,
                    tolerance,
                    settling_tolerance,
                    settling_time,
                    max_speed,
                    min_speed
                )
                if err < best_err:
                    best_err = err
                    dp[i] *= 1.05
                else:
                    p[i] += dp[i]
                    p[i] = max(p[i], 0)
                    dp[i] *= 0.9

        iteration += 1
        if DEBUG_MODE:
            brain.screen.clear_screen()
            brain.screen.set_cursor(1, 1)
            brain.screen.print("PID tune iter %d" % iteration)
            brain.screen.set_cursor(2, 1)
            brain.screen.print("Kp: %.3f  Ki: %.4f" % (p[0], p[1]))
            brain.screen.set_cursor(3, 1)
            brain.screen.print("Kd: %.3f" % p[2])

    TURN_KP, TURN_KI, TURN_KD = p[0], p[1], p[2]

    print("Tuned PID -> Kp=%.4f Ki=%.5f Kd=%.4f" % (TURN_KP, TURN_KI, TURN_KD))
    brain.screen.clear_screen()
    brain.screen.set_cursor(1, 1)
    brain.screen.print("PID tuned")
    brain.screen.set_cursor(2, 1)
    brain.screen.print("Kp: %.3f" % TURN_KP)
    brain.screen.set_cursor(3, 1)
    brain.screen.print("Ki: %.4f" % TURN_KI)
    brain.screen.set_cursor(4, 1)
    brain.screen.print("Kd: %.3f" % TURN_KD)

    return (TURN_KP, TURN_KI, TURN_KD)


def run_autotune():
    pre_auton()
    auto_tune_inertial_pid()
    while True:
        wait(1000, MSEC)


run_autotune()
