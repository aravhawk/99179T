#region VEXcode Generated Robot Configuration
from vex import *

brain = Brain()

# MUST match main.py exactly
LeftFront = Motor(Ports.PORT1, GearSetting.RATIO_18_1, False)
LeftMiddle = Motor(Ports.PORT4, GearSetting.RATIO_18_1, False)
LeftBack = Motor(Ports.PORT7, GearSetting.RATIO_18_1, True)
RightFront = Motor(Ports.PORT13, GearSetting.RATIO_18_1, True)
RightMiddle = Motor(Ports.PORT12, GearSetting.RATIO_18_1, False)
RightBack = Motor(Ports.PORT14, GearSetting.RATIO_18_1, True)

inertial_21 = Inertial(Ports.PORT21)

wait(30, MSEC)
#endregion

# ------------------------------------------
#
#   PID Autotune for 99719T V5 Robot
#   Twiddle search over Kp, Ki, Kd
#   Controller logic is an EXACT mirror of
#   main.py's inertial_turn — gyro-rate D term,
#   3-tier speed caps, same motor signs.
#
#   NOT for match use. Run on flat surface
#   with robot free to spin in place.
#
# ------------------------------------------

# Starting gains — same as main.py defaults
TURN_KP = 0.30
TURN_KI = 0.005
TURN_KD = 0.04

# Controller constants — MUST match main.py
TURN_TIMEOUT_MS = 3000
TURN_MAX_SPEED = 28
TURN_APPROACH_MAX_SPEED = 10
TURN_FINE_MAX_SPEED = 6
TURN_COARSE_MIN_SPEED = 4

TURN_FINAL_TOLERANCE = 1.0
TURN_SETTLE_TIME_MS = 200
TURN_SETTLE_RATE_DPS = 3

# Autotune config
AUTO_TUNE_TARGET_HEADING = 90
AUTO_TUNE_MAX_ITERS = 20
AUTO_TUNE_TRIALS = 2

LeftMotors = MotorGroup(LeftFront, LeftMiddle, LeftBack)
RightMotors = MotorGroup(RightFront, RightMiddle, RightBack)

LeftMotors.set_stopping(BRAKE)
RightMotors.set_stopping(BRAKE)
LeftMotors.set_max_torque(100, PERCENT)
RightMotors.set_max_torque(100, PERCENT)

def calibrate_inertial():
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

def _clamp(value, minimum, maximum):
    if value < minimum:
        return minimum
    if value > maximum:
        return maximum
    return value

def _heading_error(target, actual):
    error = target - actual
    while error > 180:
        error -= 360
    while error < -180:
        error += 360
    return error

def _wrap_heading(angle):
    while angle >= 360:
        angle -= 360
    while angle < 0:
        angle += 360
    return angle

def _turn_for_tune(target_heading, Kp, Ki, Kd):
    """
    EXACT mirror of main.py's inertial_turn, but with
    passed-in gains and metric collection.
    """
    integral = 0
    settled_start = -1
    start_time = brain.timer.time(MSEC)

    abs_error_sum = 0
    max_overshoot = 0
    initial_sign = 0
    crossed_target = False
    settled = False
    timed_out = False

    while True:
        now = brain.timer.time(MSEC)
        if now - start_time > TURN_TIMEOUT_MS:
            timed_out = True
            break

        actual_heading = inertial_21.heading(DEGREES)
        error = _heading_error(target_heading, actual_heading)

        # Gyro rate for D term — matches main.py
        turn_rate = inertial_21.gyro_rate(AxisType.ZAXIS, DPS)

        # Track overshoot
        if initial_sign == 0 and abs(error) > 0.05:
            initial_sign = 1 if error > 0 else -1

        if initial_sign != 0 and (initial_sign * error) < 0:
            crossed_target = True

        if crossed_target:
            max_overshoot = max(max_overshoot, abs(error))

        abs_error_sum += abs(error)

        # Settle check — matches main.py
        if abs(error) <= TURN_FINAL_TOLERANCE and abs(turn_rate) <= TURN_SETTLE_RATE_DPS:
            if settled_start == -1:
                settled_start = now
            elif now - settled_start >= TURN_SETTLE_TIME_MS:
                settled = True
                break
        else:
            settled_start = -1

        # Integral — matches main.py
        if abs(error) < 15:
            integral += error
        else:
            integral = 0

        # PID with gyro-rate D term — matches main.py
        motor_speed = (Kp * error) + (Ki * integral) - (Kd * turn_rate)

        # 3-tier speed cap — matches main.py
        if abs(error) > 30:
            speed_cap = TURN_MAX_SPEED
        elif abs(error) > 10:
            speed_cap = TURN_APPROACH_MAX_SPEED
        else:
            speed_cap = TURN_FINE_MAX_SPEED

        motor_speed = _clamp(motor_speed, -speed_cap, speed_cap)

        # Min speed only when far — matches main.py
        if abs(error) > 20 and abs(motor_speed) < TURN_COARSE_MIN_SPEED:
            motor_speed = TURN_COARSE_MIN_SPEED if motor_speed >= 0 else -TURN_COARSE_MIN_SPEED

        # Motor signs — matches main.py
        LeftMotors.spin(FORWARD, -motor_speed, PERCENT)
        RightMotors.spin(FORWARD, motor_speed, PERCENT)

        # Loop rate — matches main.py
        wait(20, MSEC)

    LeftMotors.stop()
    RightMotors.stop()
    wait(50, MSEC)

    elapsed_ms = brain.timer.time(MSEC) - start_time
    final_error = abs(_heading_error(target_heading, inertial_21.heading(DEGREES)))

    return (elapsed_ms, abs_error_sum, max_overshoot, final_error, settled, timed_out)

def _turn_cost(metrics):
    elapsed_ms, abs_error_sum, max_overshoot, final_error, settled, timed_out = metrics

    cost = 0
    cost += elapsed_ms * 0.10       # Prefer faster settling
    cost += abs_error_sum * 0.15    # Penalize cumulative tracking error
    cost += max_overshoot * 30      # Overshoot is expensive
    cost += final_error * 300       # Accuracy matters most

    if timed_out:
        cost += 8000
    if not settled:
        cost += 4000

    return cost

def _reset_robot_pose():
    LeftMotors.stop()
    RightMotors.stop()
    wait(200, MSEC)
    inertial_21.set_heading(0, DEGREES)
    wait(150, MSEC)

def _evaluate_pid_set(target_heading, Kp, Ki, Kd, trials):
    total_cost = 0

    # Test both directions — robots are asymmetric
    headings = [
        _wrap_heading(target_heading),
        _wrap_heading(-target_heading)
    ]

    for heading in headings:
        for trial in range(trials):
            _reset_robot_pose()
            metrics = _turn_for_tune(heading, Kp, Ki, Kd)
            total_cost += _turn_cost(metrics)
            wait(300, MSEC)

    return total_cost / (len(headings) * trials)

def auto_tune_inertial_pid(
    target_heading=AUTO_TUNE_TARGET_HEADING,
    max_iters=AUTO_TUNE_MAX_ITERS,
    trials=AUTO_TUNE_TRIALS
):
    global TURN_KP, TURN_KI, TURN_KD

    while inertial_21.is_calibrating():
        wait(100, MSEC)

    # Twiddle search
    # p = [Kp, Ki, Kd]
    # dp scaled for each gain's expected range:
    #   Kp ~ 0.1-0.5, Ki ~ 0.001-0.01, Kd ~ 0.01-0.1 (gyro-rate scale)
    p = [TURN_KP, TURN_KI, TURN_KD]
    dp = [0.06, 0.002, 0.01]

    best_err = _evaluate_pid_set(target_heading, p[0], p[1], p[2], trials)

    brain.screen.clear_screen()
    brain.screen.set_cursor(1, 1)
    brain.screen.print("Tuning... 0/%d" % max_iters)
    brain.screen.set_cursor(2, 1)
    brain.screen.print("Cost: %.1f" % best_err)

    iteration = 0
    while iteration < max_iters:
        improved_any = False

        for i in range(3):
            # Try increasing
            p[i] += dp[i]
            if p[i] < 0:
                p[i] = 0

            err = _evaluate_pid_set(target_heading, p[0], p[1], p[2], trials)

            if err < best_err:
                best_err = err
                dp[i] *= 1.1
                improved_any = True
            else:
                # Try decreasing
                p[i] -= 2 * dp[i]
                if p[i] < 0:
                    p[i] = 0

                err = _evaluate_pid_set(target_heading, p[0], p[1], p[2], trials)

                if err < best_err:
                    best_err = err
                    dp[i] *= 1.05
                    improved_any = True
                else:
                    # Neither helped, revert and shrink step
                    p[i] += dp[i]
                    if p[i] < 0:
                        p[i] = 0
                    dp[i] *= 0.75

            # Safety clamps
            p[0] = _clamp(p[0], 0.05, 1.0)   # Kp
            p[1] = _clamp(p[1], 0.0, 0.02)    # Ki
            p[2] = _clamp(p[2], 0.0, 0.15)    # Kd (gyro-rate scale)

        iteration += 1

        brain.screen.clear_screen()
        brain.screen.set_cursor(1, 1)
        brain.screen.print("Tuning %d/%d" % (iteration, max_iters))
        brain.screen.set_cursor(2, 1)
        brain.screen.print("Cost: %.1f" % best_err)
        brain.screen.set_cursor(3, 1)
        brain.screen.print("Kp=%.4f  Ki=%.5f" % (p[0], p[1]))
        brain.screen.set_cursor(4, 1)
        brain.screen.print("Kd=%.4f" % p[2])
        brain.screen.set_cursor(5, 1)
        brain.screen.print("dp: %.4f %.5f %.4f" % (dp[0], dp[1], dp[2]))

        # Early exit if steps are tiny
        if dp[0] < 0.005 and dp[1] < 0.0002 and dp[2] < 0.002:
            break

    TURN_KP, TURN_KI, TURN_KD = p[0], p[1], p[2]

    brain.screen.clear_screen()
    brain.screen.set_cursor(1, 1)
    brain.screen.print("=== TUNING DONE ===")
    brain.screen.set_cursor(2, 1)
    brain.screen.print("Kp = %.4f" % TURN_KP)
    brain.screen.set_cursor(3, 1)
    brain.screen.print("Ki = %.5f" % TURN_KI)
    brain.screen.set_cursor(4, 1)
    brain.screen.print("Kd = %.4f" % TURN_KD)
    brain.screen.set_cursor(5, 1)
    brain.screen.print("Copy these to main.py!")

    print("===== TUNED PID =====")
    print("TURN_KP = %.4f" % TURN_KP)
    print("TURN_KI = %.5f" % TURN_KI)
    print("TURN_KD = %.4f" % TURN_KD)
    print("=====================")

    return (TURN_KP, TURN_KI, TURN_KD)

# --- Run ---
calibrate_inertial()
auto_tune_inertial_pid()