#region VEXcode Generated Robot Configuration
from vex import *

# Brain should be defined by default
brain = Brain()

# Robot configuration code
LeftFront = Motor(Ports.PORT1, GearSetting.RATIO_18_1, True)
LeftMiddle = Motor(Ports.PORT2, GearSetting.RATIO_18_1, True)
LeftBack = Motor(Ports.PORT4, GearSetting.RATIO_18_1, False)
RightFront = Motor(Ports.PORT11, GearSetting.RATIO_18_1, True)
RightMiddle = Motor(Ports.PORT14, GearSetting.RATIO_18_1, True)
RightBack = Motor(Ports.PORT18, GearSetting.RATIO_18_1, False)
inertial_21 = Inertial(Ports.PORT21)

# wait for inertial sensor to fully initialize
wait(30, MSEC)

#endregion VEXcode Generated Robot Configuration

# PID auto-tuning only. Not for match use.

TURN_KP = 0.5
TURN_KI = 0.0
TURN_KD = 0.1

# === PID Autotune Config ===
# Target heading (deg) to turn to for autotune test
AUTO_TUNE_TARGET_HEADING = 90        # Typical: 45, 90, or 180

# Maximum autotune algorithm iterations (higher = more accurate but slower)
AUTO_TUNE_MAX_ITERS = 50             # Recommended: 10-30

# Number of test runs per parameter change
AUTO_TUNE_TRIALS = 5                 # More = smoother, less noise, slower

# Max milliseconds allowed for a single turn trial (safety timeout)
AUTO_TUNE_TIMEOUT_MS = 5000          # 2-5s typical depending on robot

# Acceptable final error (deg) to consider trial successful
AUTO_TUNE_TOLERANCE = 1              # 1-3 recommended

# Window of "close enough" error for settling (deg)
AUTO_TUNE_SETTLE_TOLERANCE = 2       # Usually ~2x TOLERANCE

# How long (ms) robot must remain in settle window to call trial stable
AUTO_TUNE_SETTLE_TIME_MS = 500       # 250-700ms typical

# Max motor command during PID turning (percent)
AUTO_TUNE_MAX_SPEED = 40             # Lower = gentler/safer, but may not turn fast enough

# Min motor command (prevents stalling near goal)
AUTO_TUNE_MIN_SPEED = 4              # >0 helps unstick movement if needed

LeftMotors = MotorGroup(LeftFront, LeftMiddle, LeftBack)
RightMotors = MotorGroup(RightFront, RightMiddle, RightBack)

LeftMotors.set_stopping(BRAKE)
RightMotors.set_stopping(BRAKE)
LeftMotors.set_max_torque(100, PERCENT)
RightMotors.set_max_torque(100, PERCENT)
LeftMotors.set_velocity(100, PERCENT)
RightMotors.set_velocity(100, PERCENT)


def calibrate_inertial():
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


def _clamp(value, min_value, max_value):
    return max(min(value, max_value), min_value)


def _normalize_angle_error(error):
    if error > 180:
        error -= 360
    elif error < -180:
        error += 360
    return error


def _turn_for_tune(
    target_heading,
    Kp,
    Ki,
    Kd,
    timeout_ms,
    tolerance,
    settling_tolerance,
    settling_time,
    max_speed,
    min_speed
):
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
            break

        actual_heading = inertial_21.heading(DEGREES)
        error = _normalize_angle_error(target_heading - actual_heading)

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

        LeftMotors.spin(FORWARD, -motor_speed, PERCENT)
        RightMotors.spin(FORWARD, -motor_speed, PERCENT)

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
        # Tune only one turning direction (no alternating reverse heading trials).
        heading = target_heading
        metrics = _turn_for_tune(
            heading,
            Kp,
            Ki,
            Kd,
            timeout_ms,
            tolerance,
            settling_tolerance,
            settling_time,
            max_speed,
            min_speed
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

    brain.screen.clear_screen()
    brain.screen.set_cursor(1, 1)
    brain.screen.print("Tuning... iter 0/%d" % max_iters)
    brain.screen.set_cursor(2, 1)
    brain.screen.print("Cost: %.1f" % best_err)

    iteration = 0
    while sum(dp) > 0.001 and iteration < max_iters:
        for i in range(3):
            p[i] += dp[i]
            if p[i] < 0:
                p[i] = 0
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
                continue

            p[i] -= 2 * dp[i]
            if p[i] < 0:
                p[i] = 0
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
                if p[i] < 0:
                    p[i] = 0
                dp[i] *= 0.9

        iteration += 1
        brain.screen.clear_screen()
        brain.screen.set_cursor(1, 1)
        brain.screen.print("Tuning... iter %d/%d" % (iteration, max_iters))
        brain.screen.set_cursor(2, 1)
        brain.screen.print("Cost: %.1f" % best_err)
        brain.screen.set_cursor(3, 1)
        brain.screen.print("P=%.3f I=%.4f D=%.3f" % (p[0], p[1], p[2]))

    TURN_KP, TURN_KI, TURN_KD = p[0], p[1], p[2]

    brain.screen.clear_screen()
    brain.screen.set_cursor(1, 1)
    brain.screen.print("Tuning complete!")
    brain.screen.set_cursor(2, 1)
    brain.screen.print("Kp=%.4f Ki=%.5f" % (TURN_KP, TURN_KI))
    brain.screen.set_cursor(3, 1)
    brain.screen.print("Kd=%.4f Cost=%.1f" % (TURN_KD, best_err))

    print("Tuned PID -> Kp=%.4f Ki=%.5f Kd=%.4f" % (TURN_KP, TURN_KI, TURN_KD))
    return (TURN_KP, TURN_KI, TURN_KD)


def run_autotune():
    calibrate_inertial()
    auto_tune_inertial_pid()


run_autotune()
