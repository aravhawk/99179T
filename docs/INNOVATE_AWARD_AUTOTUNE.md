# Autotune & VEX Innovate Award Guide

Internal reference for the team. Use this to understand how autotune works, how it fits our workflow, and what to document for the Innovate Award. Journalers: the sections below map directly to what should go in the notebook.

---

## Table of Contents

1. [What autotune.py Does](#what-autotuniepy-does)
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
    A[autotune.py] -->|prints best Kp, Ki, Kd| B[pid_value_store.json]
    B -->|loaded at startup| C[main.py]
    C -->|uses gains in| D[inertial_turn]
    D -->|called by| E[autonomous routines & skills]
```



- `autotune.py` runs on the robot, finds optimal gains, and prints them to the Brain screen.
- We copy those values into `pid_value_store.json` (e.g., v2: Kp=0.25, Ki=0.0009, Kd=0.053).
- `main.py` reads those gains and uses them in `inertial_turn()`.
- Our autonomous routines and skills call `inertial_turn()`, so they all benefit from the tuned values.

---

## How the Algorithm Works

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
2. If cost goes down, keeps the change and slightly grows the step
3. If not, tries decreasing the gain by the same step
4. If neither helps, reverts and shrinks the step
5. Repeats until the steps are tiny (converged) or we hit the iteration limit

### Main Functions


| Function                   | What it does                                                                                                              |
| -------------------------- | ------------------------------------------------------------------------------------------------------------------------- |
| `_turn_for_tune()`         | Runs one PID turn and records how it went: elapsed time, total error, overshoot, whether it settled or timed out.         |
| `_turn_cost()`             | Takes those metrics and produces a single number (lower is better). Penalizes error, slow turns, overshoot, and failures. |
| `_evaluate_pid_set()`      | Runs multiple trials with the same gains and averages the cost. This smooths out noise from individual runs.              |
| `auto_tune_inertial_pid()` | The main Twiddle loop. Tweaks each gain, tests it, keeps what works.                                                      |
| `_normalize_angle_error()` | Handles angle wrapping so turns like 350 to 10 degrees don't confuse the PID.                                             |
| `calibrate_inertial()`     | Calibrates the inertial sensor before tuning starts.                                                                      |


### The Cost Function

The cost function is what tells the algorithm whether a set of gains is good or bad. It combines several metrics into one number:

```
cost = abs_error_sum + (elapsed_ms * 0.1) + (max_overshoot * 15) + 5000 if failed
```


| Term                 | What it penalizes                       | Weight       |
| -------------------- | --------------------------------------- | ------------ |
| `abs_error_sum`      | Total accumulated error during the turn | 1x           |
| `elapsed_ms * 0.1`   | Slow turns                              | 0.1x         |
| `max_overshoot * 15` | Overshooting the target heading         | 15x          |
| `5000 if failed`     | Timing out or never settling            | flat penalty |


Overshoot is penalized heavily because an oscillating robot is worse than a slightly slow one. The timeout penalty ensures the algorithm avoids gains that cause the robot to spin or stall.

### Configuration Parameters

These are the knobs at the top of `autotune.py` that control how the tuning runs:


| Parameter                    | Default | What it controls                                           |
| ---------------------------- | ------- | ---------------------------------------------------------- |
| `AUTO_TUNE_TARGET_HEADING`   | 90      | Target angle for test turns (degrees)                      |
| `AUTO_TUNE_MAX_ITERS`        | 50      | Maximum Twiddle iterations                                 |
| `AUTO_TUNE_TRIALS`           | 5       | Turns per parameter set (averaged to reduce noise)         |
| `AUTO_TUNE_TIMEOUT_MS`       | 5000    | Max time for a single turn before it's considered failed   |
| `AUTO_TUNE_TOLERANCE`        | 1       | How close (degrees) the robot needs to be to count as done |
| `AUTO_TUNE_SETTLE_TOLERANCE` | 2       | Window the robot must stay within to count as "settled"    |
| `AUTO_TUNE_SETTLE_TIME_MS`   | 500     | How long the robot must stay in the settle window          |
| `AUTO_TUNE_MAX_SPEED`        | 40      | Max motor speed during turns (percent)                     |
| `AUTO_TUNE_MIN_SPEED`        | 4       | Min motor speed to prevent stalling near the target        |


### Safety

The algorithm has several safety measures so the robot doesn't do anything dangerous during tuning:

- **Timeout**: Each turn is capped at `AUTO_TUNE_TIMEOUT_MS`. If the robot hasn't settled by then, the trial is marked as failed.
- **Speed limits**: Motor output is clamped between `AUTO_TUNE_MIN_SPEED` and `AUTO_TUNE_MAX_SPEED`.
- **Integral clamping**: The integral term is clamped to [-100, 100] so it can't wind up and cause wild behavior.
- **Non-negative gains**: Kp, Ki, and Kd are floored at 0 so the algorithm can't produce negative gains.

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
2. **Engineering rigor**: Uses Twiddle/coordinate descent, a known optimization technique, adapted for the VEX platform and its constraints.
3. **Practical impact**: Better, more consistent turning leads directly to more reliable autonomous runs and higher match scores.
4. **Software focus**: Highlights our team's software and control systems work, not just hardware.
5. **Frees the team to iterate**: Mechanical changes no longer invalidate hours of tuning. We could evolve the robot freely and spend our time on skills, autonomous, and strategy instead of re-tuning PID.

---

## How to Present, Document, and Talk About It

### 1. Engineering Notebook (for journalers)

Document the full design process. This is what we need in the notebook:


| Section        | What to write                                                                                                                                                                                                  |
| -------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **Problem**    | Why manual PID tuning is slow, inconsistent, and breaks when the robot changes. Include a specific example (e.g., "After adding the new intake, our old PID values caused the robot to overshoot every turn"). |
| **Research**   | What Twiddle/coordinate descent is, how PID works, what a cost function is. Doesn't need to be long, just show we understood the concepts before building.                                                     |
| **Design**     | The cost function we chose and why. Why we penalize overshoot heavily. Why we average multiple trials. Diagrams from this doc can be adapted here.                                                             |
| **Iterations** | What went wrong early on and what we changed. Examples: initial gains were too aggressive, settling logic wasn't strict enough, had to add safety limits.                                                      |
| **Testing**    | Before/after data. Turn accuracy, time to settle, overshoot. Tables and graphs are great here.                                                                                                                 |
| **Results**    | Final tuned values, how they improved autonomous consistency, and the workflow benefit (we can now re-tune in minutes after any robot change).                                                                 |


Things to include in the notebook:

- Pseudocode or a simplified version of the Twiddle loop
- Screenshots of the Brain screen during and after a tuning run
- A table or graph showing cost decreasing over iterations
- Before/after comparison of turn accuracy
- The mermaid diagrams from this doc, redrawn as hand-drawn or printed figures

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
3. **How it works**: "It uses a Twiddle-style algorithm. It tries different Kp, Ki, Kd values, measures how well each turn performs using a cost function, and keeps the ones that reduce cost."
4. **Impact**: "We can tune in minutes instead of hours, and our turns are way more consistent."
5. **Freedom to iterate**: "The real win is that we could change the robot (add mechanisms, swap motors, adjust weight) without worrying about PID. We just re-run autotune and get back to skills and autonomous. It let us focus on what actually wins matches."
6. **Challenges**: "We had to handle overshoot, settling time, and safety limits so the robot doesn't spin out during tuning."

> **Tip:** If a judge asks "how is this different from just tuning by hand?", the answer is: it's systematic, repeatable, and fast. We don't lose knowledge when the robot changes. The algorithm finds gains that a human would take much longer to discover, and it does it the same way every time.

### 4. Live Demo (if possible)

If judges can see the robot:

- Show the Brain screen during a tuning run (it displays iteration count, current cost, and current Kp/Ki/Kd)
- Explain what the numbers mean as they change
- Compare a turn before and after tuning (if time allows, show a "bad" turn with default gains, then run autotune, then show the improved turn)

### 5. Tie-in to Competition Use

Judges want to see the innovation actually in use at the event, not just a side project:

- Explain that `inertial_turn()` in `main.py` uses the gains produced by autotune
- Show `pid_value_store.json` and how the tuned values flow into autonomous
- **Emphasize the workflow**: "When we change the robot, we don't re-tune by hand. We run autotune and get back to skills. That's why we could iterate on hardware and still spend our time on autonomous and driver practice."
- If you have time at the event, run autotune live and show the output

---

## Quick Checklist

Before the event, make sure all of these are done:

- Innovate Award Submission Form filled out and placed in the notebook
- Notebook documents the full process: problem, research, design, iterations, testing, results
- Clear explanation of the Twiddle-style algorithm and cost function in the notebook
- Before/after data or screenshots included
- Connection between `autotune.py`, `pid_value_store.json`, `main.py`, and autonomous is clearly shown
- "Freedom to iterate" angle explained: autotune lets us change the robot without re-tuning, so we focus on skills and strategy
- Whole team can explain the system in 2 to 3 minutes
- Optional: live demo of autotune running on the robot prepared and tested

