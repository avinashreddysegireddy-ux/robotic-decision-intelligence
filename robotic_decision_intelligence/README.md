# Robotic Decision Intelligence

A simple base project: a robot in a grid world completes prioritized tasks while
avoiding walls, weighing hazards, and managing its battery.

## Pipeline
1. SENSE  - read position, battery, pending tasks
2. PLAN   - A* finds the cheapest path to every option (tasks + charger)
3. DECIDE - utility = priority value - travel cost; infeasible options
            (not enough battery to finish and return) are rejected
4. ACT    - follow the path, complete the task or recharge, repeat

## Run
    python main.py

Requires Python 3.8+. No external libraries.
Set `animate=True` in the last line of main.py for live console animation.

## Customize
- `LAYOUT`, `HAZARD_COST`, `MAX_BATTERY`, `CHARGER` - environment settings
- `DecisionEngine` weights (W_PRIORITY, W_COST, W_BATTERY, SAFETY_MARGIN) - behavior
