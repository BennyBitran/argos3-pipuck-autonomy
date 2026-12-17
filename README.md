# Autonomous Pi-Puck Robot Controllers (ARGoS3 / C++)

Autonomous mobile robotics navigation and control architectures implemented in **C++** for the **Pi-Puck** differential-drive platform inside the **ARGoS3** physics simulator.

![ARGoS3 Pi-Puck Occluded Mission Arena and Behavior Tree](assets/pipuck_mission_arena.png)


> **Scope:** Contains completed navigation exercises (`ex1_fsm_exploration` and `ex2_behavior_tree_navigation`).

---

## 1. Behavior-Tree Multi-Waypoint & Battery-Aware Navigation (`ex2_behavior_tree_navigation/`)

Visits three colored beacons (`Red → Green → Blue`) in strict sequence across an obstacle-cluttered `4m × 4m` arena where targets may be visually occluded, monitors onboard battery energy, autonomously returns to the origin charger to recharge mid-mission, resumes from the interrupted target, and docks back home within a 10-minute simulated budget.

### Executive Behavior Tree Architecture

```mermaid
flowchart TD
    Root["Selector (Mission Executive)"] --> Recharge["Sequence: Low-Battery Return"]
    Root --> Mission["Sequence: Sequential Beacon Visit"]
    Root --> Home["Sequence: Return & Dock at Charger"]

    Recharge --> NeedCharge["NeedRecharge?"]
    Recharge --> NavCharger["NavigateToCharger (Bug / Obstacle Avoid)"]
    Recharge --> WaitCharge["WaitUntilCharged"]

    Mission --> HasTarget["HasRemainingLight?"]
    Mission --> NavTarget["ApproachLight / ExploreOccluded"]
    Mission --> Dwell["DwellStill (2s < 1 cm/s within 15 cm)"]

    Home --> AllDone["AllLightsVisited?"]
    Home --> GoHome["ReturnToOrigin"]
```

- **Custom Behavior Tree Engine (`controllers/bt_engine.hpp/.cpp`):** Zero external dependencies; clean `Sequence`, `Selector`, `Condition`, and `Action` nodes returning `SUCCESS / FAILURE / RUNNING`.
- **Shared Blackboard (`controllers/blackboard.hpp/.cpp`):** Tracks visited light bitmask, current mission phase, odometry/charger coordinates, battery state, and camera/rangefinder readings.
- **Navigation & Leaf Behaviors (`controllers/navigation.hpp/.cpp`, `controllers/leaves.hpp/.cpp`):** Reactive obstacle avoidance and target alignment using camera + proximity sensors.

---

## 2. FSM Reactive Exploration (`ex1_fsm_exploration/`)

Finite-State-Machine controller (`controllers/controller1.hpp/.cpp`) driving differential wheel velocities and RGB status LEDs (`DRIVE_FORWARD`, `TURN_LEFT`, `TURN_RIGHT`) from rangefinder sensor readings to explore bounded arenas collision-free.

---

## Build & Run (Ubuntu 24.04 + ARGoS3 / `pipuck_sim`)

Each exercise is an independent CMake workspace requiring `argos3` and the `pipuck` plugin:

```bash
cd ex2_behavior_tree_navigation
./compile_ws.sh
argos3 -c experiments/<config>.argos
```
