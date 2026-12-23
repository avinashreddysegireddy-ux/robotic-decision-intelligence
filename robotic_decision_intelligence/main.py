"""
Robotic Decision Intelligence - simple base project
---------------------------------------------------
A robot in a grid world must complete tasks, avoid obstacles/hazards and keep
its battery alive. Each cycle it runs a Sense -> Plan -> Decide -> Act loop:

  SENSE   read position, battery, remaining tasks
  PLAN    A* finds the cheapest path to every option (each task + charger)
  DECIDE  a utility function scores each option and picks the best feasible one
  ACT     the robot follows the path one step at a time

Pure Python (standard library only). Run:  python robotic_decision_intelligence.py
"""

import heapq
import time
from dataclasses import dataclass

# ----------------------------- Environment ----------------------------------
LAYOUT = [
    "............",
    ".##....#....",
    ".#..T..#..T.",
    ".#.....#....",
    "...##..###.#",
    ".......#....",
    ".T..H..#.H..",
    "...##.......",
    ".......##.T.",
    ".H.....#....",
    ".......#..T.",
    "............",
]
# '.' free  '#' wall  'H' hazard (passable but risky)  'T' task
PRIORITY = {}           # filled when tasks are loaded (position -> priority)
HAZARD_COST = 6         # extra path cost for stepping on a hazard
MAX_BATTERY = 60
CHARGER = (0, 0)        # (row, col)


class World:
    def __init__(self, layout):
        self.grid = [list(r) for r in layout]
        self.rows, self.cols = len(self.grid), len(self.grid[0])
        self.tasks = {}
        for r in range(self.rows):
            for c in range(self.cols):
                if self.grid[r][c] == "T":
                    # priority 1-5, assigned deterministically for reproducibility
                    self.tasks[(r, c)] = (r * 7 + c * 3) % 5 + 1

    def passable(self, p):
        r, c = p
        return 0 <= r < self.rows and 0 <= c < self.cols and self.grid[r][c] != "#"

    def step_cost(self, p):
        return 1 + (HAZARD_COST if self.grid[p[0]][p[1]] == "H" else 0)

    def neighbors(self, p):
        r, c = p
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            q = (r + dr, c + dc)
            if self.passable(q):
                yield q


# ----------------------------- Planning (A*) --------------------------------
def astar(world, start, goal):
    """Return (path, cost) or (None, inf)."""
    h = lambda p: abs(p[0] - goal[0]) + abs(p[1] - goal[1])
    open_set = [(h(start), 0, start)]
    came, best = {}, {start: 0}
    while open_set:
        _, g, cur = heapq.heappop(open_set)
        if cur == goal:
            path = [cur]
            while cur in came:
                cur = came[cur]
                path.append(cur)
            return path[::-1], g
        if g > best.get(cur, float("inf")):
            continue
        for nb in world.neighbors(cur):
            ng = g + world.step_cost(nb)
            if ng < best.get(nb, float("inf")):
                best[nb] = ng
                came[nb] = cur
                heapq.heappush(open_set, (ng + h(nb), ng, nb))
    return None, float("inf")


# ----------------------------- Decision Engine ------------------------------
@dataclass
class Option:
    name: str
    target: tuple
    path: list
    cost: float
    utility: float
    feasible: bool
    reason: str


class DecisionEngine:
    W_PRIORITY = 10.0   # value of finishing a task
    W_COST = 1.0        # penalty per unit of travel cost
    W_BATTERY = 0.8     # urgency of recharging per missing battery unit
    SAFETY_MARGIN = 5   # always keep this much battery in reserve

    def evaluate(self, world, pos, battery, tasks):
        options = []

        # Option: each pending task
        for tpos, prio in tasks.items():
            path, cost = astar(world, pos, tpos)
            if path is None:
                continue
            _, back = astar(world, tpos, CHARGER)           # can we return after?
            feasible = battery - cost - back >= self.SAFETY_MARGIN
            util = prio * self.W_PRIORITY - cost * self.W_COST
            reason = f"priority={prio}, cost={cost:.0f}, return={back:.0f}"
            if not feasible:
                reason += " (not enough battery to finish and return)"
            options.append(Option(f"Task@{tpos}", tpos, path, cost, util, feasible, reason))

        # Option: recharge
        if pos != CHARGER:
            path, cost = astar(world, pos, CHARGER)
            feasible = path is not None and battery - cost >= 0
            util = (MAX_BATTERY - battery) * self.W_BATTERY - cost * self.W_COST
            # Low battery makes recharging dominant
            if battery < MAX_BATTERY * 0.35:
                util += 100
            options.append(Option("Recharge", CHARGER, path, cost, util, feasible,
                                  f"battery={battery}, cost={cost:.0f}"))
        return options

    def decide(self, options):
        feasible = [o for o in options if o.feasible]
        if not feasible:
            return None
        return max(feasible, key=lambda o: o.utility)


# ----------------------------- Robot ----------------------------------------
class Robot:
    def __init__(self, world):
        self.world = world
        self.pos = CHARGER
        self.battery = MAX_BATTERY
        self.score = 0
        self.steps = 0
        self.engine = DecisionEngine()
        self.log = []

    def render(self):
        out = []
        for r in range(self.world.rows):
            row = ""
            for c in range(self.world.cols):
                if (r, c) == self.pos:
                    row += "R "
                elif (r, c) == CHARGER:
                    row += "C "
                elif (r, c) in self.world.tasks:
                    row += f"{self.world.tasks[(r, c)]} "
                else:
                    row += self.world.grid[r][c].replace("T", ".") + " "
            out.append(row)
        return "\n".join(out)

    def run(self, animate=False, max_steps=300):
        while self.world.tasks and self.steps < max_steps:
            # SENSE + PLAN
            options = self.engine.evaluate(self.world, self.pos, self.battery,
                                           self.world.tasks)
            # DECIDE
            choice = self.engine.decide(options)
            if choice is None:
                print("No feasible option. Robot stops.")
                break
            self._announce(options, choice)
            # ACT
            self._follow(choice, animate)
            if self.pos == CHARGER and choice.name == "Recharge":
                self.battery = MAX_BATTERY
                print("   -> Recharged to full.\n")
            elif choice.target in self.world.tasks and self.pos == choice.target:
                prio = self.world.tasks.pop(choice.target)
                self.world.grid[choice.target[0]][choice.target[1]] = "."
                self.score += prio * 10
                print(f"   -> Task completed! +{prio * 10} points\n")
        self._summary()

    def _announce(self, options, choice):
        print(f"[Step {self.steps}] pos={self.pos} battery={self.battery}")
        for o in sorted(options, key=lambda o: -o.utility):
            tag = "FEASIBLE " if o.feasible else "REJECTED "
            print(f"   {tag}{o.name:<14} utility={o.utility:7.1f}  ({o.reason})")
        print(f"   DECISION: {choice.name}")

    def _follow(self, choice, animate):
        for p in choice.path[1:]:
            self.battery -= self.world.step_cost(p)
            self.pos = p
            self.steps += 1
            if animate:
                print("\033[H\033[J" + self.render() +
                      f"\nBattery: {self.battery}  Score: {self.score}")
                time.sleep(0.08)

    def _summary(self):
        print("=" * 50)
        print(f"Finished. Score={self.score}  Steps={self.steps}  "
              f"Battery={self.battery}  Tasks left={len(self.world.tasks)}")
        print("=" * 50)


if __name__ == "__main__":
    world = World(LAYOUT)
    print("Initial world (R=robot, C=charger, digits=task priority, "
          "#=wall, H=hazard)\n")
    robot = Robot(world)
    print(robot.render(), "\n")
    robot.run(animate=False)   # set animate=True for live console animation
