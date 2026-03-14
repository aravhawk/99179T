# Autotune & VEX Innovate Award Guide

Internal reference for the team. Use this to understand how autotune works, how it fits our workflow, and what to document for the Innovate Award. Journalers: the sections below map directly to what should go in the notebook.

---

## Table of Contents

1. [What autotune.py Does](#what-autotunepy-does)
2. [How the Algorithm Works](#how-the-algorithm-works)
3. [Why This Lets Us Focus on What Actually Matters](#why-this-lets-us-focus-on-what-actually-matters)
4. [VEX Innovate Award (State Competition)](#vex-innovate-award-state-competition)
5. [How to Present, Document, and Talk About It](#how-to-present-document-and-talk-about-it)
6. [Quick Checklist](#quick-checklist)

---

## What `autotune.py` Does

`autotune.py` is a PID auto-tuning system for inertial turning. It runs directly on the robot and finds good Kp, Ki, and Kd values automatically instead of us guessing and testing by hand.

### The Problem

Inertial turns rely on PID control. The three gains (Kp, Ki, Kd) need to be dialed in for the robot to turn accurately, and the right values depend on the robot's weight, motors, friction, wheel type, and more. Normally this means:

1. Pick some starting values
2. Run a turn, watch it overshoot or undershoot
3. Tweak a number, repeat
4. Hope you remember which combination worked best

This takes a long time, and the values break every time the robot changes.

### The Solution

We wrote an algorithm that does this automatically. It uses a **Twiddle-style coordinate descent**: it systematically tries small changes to each gain, measures how well the robot turned, and keeps the changes that improve performance.

### How It Connects to the Rest of the Code

```mermaid
flowchart LR
    A[autotune.py] -->|prints best Kp, Ki, Kd| B[Brain screen & console]
    B -->|we copy values into| C[main.py]
    C -->|uses gains in| D[inertial_turn]
    D -->|called by| E[autonomous routines & skills]
```

- `autotune.py` runs on the robot, finds optimal gains, and displays them on the Brain screen and prints them to the console.
- We manually copy those values into `main.py`'s PID constants (e.g., `TURN_KP`, `TURN_KI`, `TURN_KD`).
- `main.py` uses those gains in `inertial_turn()`.
- Our autonomous routines and skills call `inertial_turn()`, so they all benefit from the tuned values.

---

## How the Algorithm Works

### The PID Controller

The turn controller in `autotune.py` is an **exact mirror** of the one in `main.py`. This is critical: the gains are only useful if they're tuned against the same controller that will use them in competition. Key details of the controller:

- **Gyro-rate D term**: The derivative term uses the inertial sensor's gyro rate (`gyro_rate` on the Z axis in degrees per second) rather than differencing the error. This gives a cleaner, less noisy derivative signal.
- **Conditional integral**: The integral term only accumulates when the error is small (< 15 degrees). When the error is large, the integral resets to zero. This prevents integral windup during the early part of a turn.
- **3-tier speed cap**: Motor speed is capped based on how far the robot is from the target:
  - `> 30 degrees` away: capped at 28% (coarse)
  - `> 10 degrees` away: capped at 10% (approach)
  - `<= 10 degrees` away: capped at 6% (fine)
- **Minimum speed floor**: When the robot is far from the target (> 20 degrees) and PID output is too low, a minimum speed of 4% is enforced to prevent stalling.
- **Settle condition**: The robot counts as "settled" when both the heading error is within 1.0 degree **and** the gyro rate is below 3 degrees per second, sustained for at least 200ms.

### High-Level Flow

```mermaid
flowchart TD
    A[Calibrate inertial sensor] --> B[Set starting Kp, Ki, Kd]
    B --> C[Run test turns with current gains]
    C --> D[Calculate average cost]
    D --> E{Try nudging a gain up}
    E -->|Cost improved| F[Keep the change, grow step size]
    E -->|Cost didn't improve| G{Try nudging it down}
    G -->|Cost improved| F
    G -->|Still no improvement| H[Revert, shrink step size]
    F --> I{More gains to try?}
    H --> I
    I -->|Yes| E
    I -->|No, next iteration| C
    C --> J{Converged or max iterations?}
    J -->|No| E
    J -->|Yes| K[Print best Kp, Ki, Kd to Brain]
```

This is the Twiddle algorithm. For each of the three gains (Kp, Ki, Kd), it:

1. Tries increasing the gain by a step amount
2. If cost goes down, keeps the change and grows the step by 10%
3. If not, tries decreasing the gain by the same step
4. If that helps, keeps it and grows the step by 5%
5. If neither helps, reverts and shrinks the step by 25%
6. Repeats until the steps are tiny (converged) or we hit the iteration limit

### Bidirectional Testing

Each set of gains is tested turning **both directions** (positive and negative target heading). Real robots are mechanically asymmetric — friction, weight distribution, and motor differences mean a turn to the left and a turn to the right don't behave the same. By testing both directions and averaging the cost, the algorithm finds gains that work well regardless of turn direction.

### Main Functions


| Function                   | What it does                                                                                                                                      |
| -------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------- |
| `_turn_for_tune()`         | Runs one PID turn and records metrics: elapsed time, cumulative error, overshoot, final error, whether it settled, and whether it timed out.      |
| `_turn_cost()`             | Takes those metrics and produces a single cost number (lower is better). Penalizes final error most heavily, plus overshoot, tracking error, and time. |
| `_evaluate_pid_set()`      | Runs multiple trials in both directions with the same gains and averages the cost. This smooths out noise and accounts for robot asymmetry.       |
| `_reset_robot_pose()`      | Stops motors and resets the inertial heading to 0 between trials so each turn starts from a known state.                                          |
| `auto_tune_inertial_pid()` | The main Twiddle loop. Tweaks each gain, tests it, keeps what works. Displays progress on the Brain screen.                                       |
| `_heading_error()`         | Computes the shortest-path error between two headings, handling the 0/360 wraparound.                                                            |
| `_wrap_heading()`          | Normalizes an angle into the 0-360 range so negative target headings become valid headings.                                                       |
| `_clamp()`                 | Constrains a value between a minimum and maximum. Used for speed limits and gain safety bounds.                                                   |
| `calibrate_inertial()`     | Calibrates the inertial sensor and zeroes the heading before tuning starts.                                                                       |


### The Cost Function

The cost function is what tells the algorithm whether a set of gains is good or bad. It combines several metrics into one number:

```
cost = (elapsed_ms * 0.10)
     + (abs_error_sum * 0.15)
     + (max_overshoot * 30)
     + (final_error * 300)
     + 8000 if timed_out
     + 4000 if not settled
```


| Term                    | What it penalizes                              | Weight       |
| ----------------------- | ---------------------------------------------- | ------------ |
| `final_error * 300`     | How far off the robot is when the turn ends    | 300x         |
| `max_overshoot * 30`    | Overshooting the target heading                | 30x          |
| `abs_error_sum * 0.15`  | Total accumulated error during the turn        | 0.15x        |
| `elapsed_ms * 0.10`     | Slow turns                                     | 0.10x        |
| `8000 if timed_out`     | Turn exceeded the timeout and never finished   | flat penalty |
| `4000 if not settled`   | Robot finished but never held steady at target  | flat penalty |


**Final accuracy is king.** The 300x weight on `final_error` means the algorithm prioritizes ending up at the right heading above everything else. Overshoot is the next biggest concern at 30x, because an oscillating robot wastes time and is unpredictable. The timeout and not-settled penalties are large flat costs that steer the algorithm away from gains that cause the robot to spin, stall, or oscillate indefinitely.

### Configuration Parameters

There are two groups of parameters at the top of `autotune.py`:

**Controller constants** (must match `main.py`):

| Parameter                | Value | What it controls                                                        |
| ------------------------ | ----- | ----------------------------------------------------------------------- |
| `TURN_TIMEOUT_MS`        | 3000  | Max time for a single turn before it's considered timed out             |
| `TURN_MAX_SPEED`         | 28    | Max motor speed when far from target (> 30 degrees), percent            |
| `TURN_APPROACH_MAX_SPEED`| 10    | Max motor speed in approach zone (10-30 degrees), percent               |
| `TURN_FINE_MAX_SPEED`    | 6     | Max motor speed in fine zone (<= 10 degrees), percent                   |
| `TURN_COARSE_MIN_SPEED`  | 4     | Min motor speed when far from target (> 20 degrees) to prevent stalling |
| `TURN_FINAL_TOLERANCE`   | 1.0   | How close (degrees) the robot needs to be to count as settled           |
| `TURN_SETTLE_TIME_MS`    | 200   | How long the robot must stay within tolerance to count as settled        |
| `TURN_SETTLE_RATE_DPS`   | 3     | Max gyro rate (degrees/sec) allowed during settling                     |

**Autotune parameters**:

| Parameter                  | Value | What it controls                                       |
| -------------------------- | ----- | ------------------------------------------------------ |
| `AUTO_TUNE_TARGET_HEADING` | 90    | Target angle for test turns (degrees)                  |
| `AUTO_TUNE_MAX_ITERS`      | 20    | Maximum Twiddle iterations                             |
| `AUTO_TUNE_TRIALS`         | 2     | Turns per direction per parameter set (averaged)       |

With 2 trials and 2 directions, each evaluation runs **4 total turns**.

### Safety

The algorithm has several safety measures so the robot doesn't do anything dangerous during tuning:

- **Timeout**: Each turn is capped at 3000ms. If the robot hasn't settled by then, the trial is marked as timed out and receives an 8000-point cost penalty.
- **3-tier speed caps**: Motor output is capped at 28%, 10%, or 6% depending on distance from the target. The robot slows down as it approaches.
- **Minimum speed floor**: When far from target (> 20 degrees), output is floored at 4% so the robot doesn't stall.
- **Conditional integral reset**: The integral term resets to zero when the error exceeds 15 degrees, preventing windup during large turns.
- **Gain safety clamps**: After each Twiddle step, gains are clamped to safe ranges:
  - Kp: 0.05 to 1.0
  - Ki: 0.0 to 0.02
  - Kd: 0.0 to 0.15
- **Non-negative gains**: Gains are floored at 0 at every step so the algorithm can't produce negative values.
- **Early convergence exit**: If all three step sizes shrink below their thresholds (Kp < 0.005, Ki < 0.0002, Kd < 0.002), tuning stops early rather than wasting time on negligible changes.

### Starting Values and Step Sizes

The algorithm starts from the same defaults used in `main.py`:

| Gain | Starting value | Initial step size (`dp`) |
| ---- | -------------- | ------------------------ |
| Kp   | 0.30           | 0.06                     |
| Ki   | 0.005          | 0.002                    |
| Kd   | 0.04           | 0.01                     |

The step sizes are scaled to each gain's expected range: Kp varies over tenths, Ki over thousandths, and Kd over hundredths (gyro-rate scale).

---

## Why This Lets Us Focus on What Actually Matters

The real win is that we stopped worrying about PID.

Every time we change the robot (new motors, different weight, swapped wheels, added mechanisms), the old Kp, Ki, and Kd values go out the window. Without autotune, each mechanical change would mean hours of manual tuning and re-testing. That time would come straight out of what we actually care about: building skills, refining autonomous, and iterating on strategy.

### The Workflow Shift

```mermaid
flowchart LR
    subgraph before["Before Autotune"]
        direction TB
        B1[Change robot] --> B2[Spend hours re-tuning PID]
        B2 --> B3[Finally get back to skills]
    end

    subgraph after["With Autotune"]
        direction TB
        A1[Change robot] --> A2[Run autotune in minutes]
        A2 --> A3[Immediately focus on skills]
    end
```



| Without Autotune                                                    | With Autotune                                              |
| ------------------------------------------------------------------- | ---------------------------------------------------------- |
| Change robot, spend hours re-tuning PID, finally get back to skills | Change robot, run autotune (minutes), then focus on skills |
| Fear of breaking "good" PID values slows us down                    | Iterate freely on hardware; gains adapt automatically      |
| PID tuning competes with strategy and code                          | PID tuning is handled; we invest in what wins matches      |


We could evolve the robot without it evolving our schedule. Add a new intake, shift battery placement, swap wheels. Autotune handles it. That freed us to put our energy into the code that actually drives performance: autonomous sequences, driver skills, and game logic. The control system became infrastructure, not a bottleneck.

**For the notebook and judges:** This is the angle we want to hit. We didn't just solve a tuning problem. We removed it from the critical path so we could focus on the work that matters.

---

## VEX Innovate Award (State Competition)

The **Innovate Award** recognizes an effective and well-documented design process for a novel aspect of a team's robot design or gameplay strategy. The submitted element must be:

- **Unique or uncommon** among teams at the event
- **Well-documented** from conception through execution
- **Currently in use** at the event
- **Clearly explained** in the notebook and interview

### Why `autotune.py` Qualifies

1. **Novelty**: Most VEX teams tune PID manually. An on-robot auto-tuner is uncommon, especially one using a real optimization algorithm.
2. **Engineering rigor**: Uses Twiddle/coordinate descent, a known optimization technique, adapted for the VEX platform and its constraints (limited compute, real-time motor control, noisy sensor data).
3. **Practical impact**: Better, more consistent turning leads directly to more reliable autonomous runs and higher match scores.
4. **Software focus**: Highlights our team's software and control systems work, not just hardware.
5. **Frees the team to iterate**: Mechanical changes no longer invalidate hours of tuning. We could evolve the robot freely and spend our time on skills, autonomous, and strategy instead of re-tuning PID.
6. **Thoughtful design details**: Bidirectional testing for asymmetry, a multi-term cost function weighted toward accuracy, 3-tier speed caps, and multiple convergence safeguards show depth of engineering thought.

---

## How to Present, Document, and Talk About It

### 1. Engineering Notebook (for journalers)

Document the full design process. This is what we need in the notebook:


| Section        | What to write                                                                                                                                                                                                  |
| -------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **Problem**    | Why manual PID tuning is slow, inconsistent, and breaks when the robot changes. Include a specific example (e.g., "After adding the new intake, our old PID values caused the robot to overshoot every turn"). |
| **Research**   | What Twiddle/coordinate descent is, how PID works, what a cost function is. Doesn't need to be long, just show we understood the concepts before building.                                                     |
| **Design**     | The cost function we chose and why. Why final accuracy has the highest weight (300x). Why we test both turn directions. Why we use a gyro-rate D term. Diagrams from this doc can be adapted here.              |
| **Iterations** | What went wrong early on and what we changed. Examples: initial gains were too aggressive, settling logic wasn't strict enough, had to add safety limits, needed bidirectional testing for asymmetry.            |
| **Testing**    | Before/after data. Turn accuracy, time to settle, overshoot. Tables and graphs are great here.                                                                                                                 |
| **Results**    | Final tuned values, how they improved autonomous consistency, and the workflow benefit (we can now re-tune in minutes after any robot change).                                                                 |


Things to include in the notebook:

- Pseudocode or a simplified version of the Twiddle loop
- Screenshots of the Brain screen during and after a tuning run
- A table or graph showing cost decreasing over iterations
- Before/after comparison of turn accuracy
- The mermaid diagrams from this doc, redrawn as hand-drawn or printed figures
- The cost function formula and a brief explanation of why each term is weighted the way it is

### 2. Innovate Award Submission Form

Use the official **Innovate Award Submission Information Form** and include:

- **Team number**: 99719T
- **Novel aspect**: "On-robot PID auto-tuning for inertial turning using a Twiddle-style optimization algorithm."
- **Page references**: Exact pages/sections in the notebook where the development is documented.

Place the form immediately after the cover page or in a clearly labeled section.

### 3. Interview Talking Points

When judges ask about it, have a short, clear story ready. Practice this so it sounds natural:

1. **Problem**: "We needed consistent turns for autonomous. Manual tuning took too long and the values broke every time we changed the robot."
2. **Solution**: "We built an auto-tuner that runs on the robot and finds good PID gains automatically."
3. **How it works**: "It uses a Twiddle-style algorithm. It tries different Kp, Ki, Kd values, runs test turns in both directions, measures how well each turn performs using a cost function that prioritizes accuracy, and keeps the values that reduce cost."
4. **Impact**: "We can tune in minutes instead of hours, and our turns are way more consistent."
5. **Freedom to iterate**: "The real win is that we could change the robot (add mechanisms, swap motors, adjust weight) without worrying about PID. We just re-run autotune and get back to skills and autonomous. It let us focus on what actually wins matches."
6. **Challenges**: "We had to handle overshoot, settling time, bidirectional asymmetry, and safety limits so the robot doesn't spin out during tuning. We also had to make sure the tuning controller exactly mirrors the competition controller, or the gains wouldn't transfer."

> **Tip:** If a judge asks "how is this different from just tuning by hand?", the answer is: it's systematic, repeatable, and fast. We don't lose knowledge when the robot changes. The algorithm finds gains that a human would take much longer to discover, and it does it the same way every time. It also tests both turn directions, which is something humans rarely do consistently.

### 4. Live Demo (if possible)

If judges can see the robot:

- Show the Brain screen during a tuning run (it displays iteration count, current cost, current Kp/Ki/Kd, and step sizes)
- Explain what the numbers mean as they change — cost should decrease, step sizes should shrink as it converges
- Compare a turn before and after tuning (if time allows, show a "bad" turn with default gains, then run autotune, then show the improved turn)

### 5. Tie-in to Competition Use

Judges want to see the innovation actually in use at the event, not just a side project:

- Explain that `inertial_turn()` in `main.py` uses the gains produced by autotune
- Show how the tuned values (`TURN_KP`, `TURN_KI`, `TURN_KD`) in `main.py` came from an autotune run
- **Emphasize the workflow**: "When we change the robot, we don't re-tune by hand. We run autotune, copy the gains into main.py, and get back to skills. That's why we could iterate on hardware and still spend our time on autonomous and driver practice."
- Point out that the controller in `autotune.py` is an exact mirror of the one in `main.py` — same speed caps, same D term, same settling logic — so the gains transfer directly
- If you have time at the event, run autotune live and show the output

---

## Quick Checklist

Before the event, make sure all of these are done:

- Innovate Award Submission Form filled out and placed in the notebook
- Notebook documents the full process: problem, research, design, iterations, testing, results
- Clear explanation of the Twiddle-style algorithm and cost function in the notebook
- Before/after data or screenshots included
- Connection between `autotune.py`, `main.py`, and autonomous is clearly shown
- "Freedom to iterate" angle explained: autotune lets us change the robot without re-tuning, so we focus on skills and strategy
- Whole team can explain the system in 2 to 3 minutes
- Team can explain why the tuning controller mirrors the competition controller
- Optional: live demo of autotune running on the robot prepared and tested
