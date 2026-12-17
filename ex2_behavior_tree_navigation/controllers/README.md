# Exercise 2 - Controller Documentation (Author: Benny Bitran)

**Student ID:** ``

## Overview

This controller drives a Pi-puck robot through the three colored lights (`red`, `green`, `blue`) in the order given by `<params order="..." />` in the `.argos` file. At each target light, the robot stops inside the `15 cm` ring (`< 1 cm/s`) for at least `2` consecutive seconds, monitors its battery to recharge when needed without losing mission progress, and returns to hold stationary on the home charger once all three lights have been visited.

All executive and control logic lives under `controllers/` and ticks a custom C++17 Behavior Tree once per `ControlStep()` without any mission `if`-logic outside the tree:

- `controllers/bt_engine.hpp`, `controllers/bt_engine.cpp`: custom Behavior Tree engine (`CBTNode`, `CSequence`, `CFallback`, `CReactiveFallback`, `CReactiveSequence`, `CInverter`, `CForceFailure`, `CRetryUntilSuccessful`).
- `controllers/blackboard.hpp`, `controllers/blackboard.cpp`: shared `SBlackboard` holding per-step sensor readings in SI units (meters, radians, seconds) and persistent mission state (`CurrentTargetIndex`, cached world coordinates of spotted lights, loop-pruned breadcrumb trail toward home, and battery hysteresis flags), plus `CConditionNode` (`const` read-only predicates) and `CLeafControllerNode` (`OnStart` / `OnStep` / `OnHalt` lifecycle with automatic LED ring color).
- `controllers/navigation.hpp`, `controllers/navigation.cpp`: curvature-preserving differential-drive wheel saturation, heading P-control combined with soft rangefinder repulsion near obstacles, and breadcrumb lookahead selection.
- `controllers/leaves.hpp`, `controllers/leaves.cpp`: single-responsibility condition nodes and action leaf controllers.
- `controllers/controller2.hpp`, `controllers/controller2.cpp`: ARGoS `Controller2` class that sets up sensors/actuators, builds the Behavior Tree in `Init()`, and runs `Tick()` once per `ControlStep()`.

## Behavior Tree Structure

```text
Root: [ReactiveFallback] ExecutiveRoot
│
├── [Sequence] BatteryGuardAndRecharge
│   ├── (NeedRecharge?)
│   ├── [Fallback] EnsureAtCharger
│   │   ├── (IsAtCharger?)
│   │   └── [ReactiveFallback] SafeNavigateToCharger
│   │       ├── [ForceFailure] -> [Sequence] ((IsObstacleBlocking?), <AvoidObstacle>)
│   │       └── [RetryUntilSuccessful(100)] -> [Fallback] (<GoToCharger>, [ForceFailure] -> <WanderUnstick>)
│   └── <RechargeBattery>
│
├── [Sequence] ReturnHomePhase
│   ├── (AllLightsVisited?)
│   ├── [Fallback] EnsureAtHome
│   │   ├── (IsAtHome?)
│   │   └── [ReactiveFallback] SafeNavigateHome
│   │       ├── [ForceFailure] -> [Sequence] ((IsObstacleBlocking?), <AvoidObstacle>)
│   │       └── [RetryUntilSuccessful(100)] -> [Fallback] (<ReturnHome>, [ForceFailure] -> <WanderUnstick>)
│   └── <HoldAtHome>
│
└── [Sequence] VisitNextLightPhase
    ├── [Inverter] -> (AllLightsVisited?)
    ├── [Fallback] EnsureAtTargetLight
    │   ├── (IsAtTargetLight?)
    │   └── [ReactiveFallback] AcquireAndApproachLight
    │       ├── [ForceFailure] -> [Sequence] ((IsObstacleBlocking?), <AvoidObstacle>)
    │       ├── [ReactiveSequence] ((IsTargetVisible?), <ApproachLight>)
    │       ├── [ReactiveSequence] ((HasRememberedTargetPos?), [RetryUntilSuccessful(2)] -> [Fallback] (<GoToRememberedLight>, [ForceFailure] -> <WanderUnstick>))
    │       └── [RetryUntilSuccessful(100)] -> [Fallback] (<SweepSearch>, [ForceFailure] -> <WanderUnstick>)
    ├── <HoldAtLight>
    └── <AdvanceTarget>
```

## Action Leaves and LED Colors

Every action leaf inherits from `CLeafControllerNode`, runs one control step per tick, and sets the Pi-puck LED ring to its own unique color:

| Leaf Class | LED Color (`CColor` / RGB) | Role | Return Conditions (`SUCCESS` / `FAILURE` / `RUNNING`) |
|---|---|---|---|
| `CAvoidObstacle` | **Orange** (`CColor::ORANGE`, `255, 140, 0`) | Follow a blocking wall or box at `9.5 cm` standoff using PD side-distance control and corner turning. | `SUCCESS`: corridor toward goal clear and closer than entry (or open space); `FAILURE`: closed-island loop or `14 s` timeout; `RUNNING`: contouring obstacle. |
| `CGoToCharger` | **Purple** (`CColor::PURPLE`, `160, 32, 240`) | Drive back to `Battery().Home()` when battery runs low (direct heading steering with breadcrumb fallback on stall). | `SUCCESS`: within `0.10 m` of charger; `FAILURE`: `4.5 s` driving stall without progress; `RUNNING`: driving to charger. |
| `CRechargeBattery` | **Yellow** (`CColor::YELLOW`, `255, 255, 0`) | Hold `(0, 0)` on the charger pad until battery reaches `99%`. | `SUCCESS`: `Battery().Level() >= 99%`; `FAILURE`: outside `0.14 m` of charger; `RUNNING`: charging. |
| `CApproachLight` | **Cyan** (`CColor::CYAN`, `0, 255, 255`) | Drive toward the currently visible target light using live camera angle/distance and soft obstacle repulsion. | `SUCCESS`: target light visible within `0.06 m`; `FAILURE`: target light lost from view; `RUNNING`: approaching target. |
| `CGoToRememberedLight` | **Magenta** (`CColor::MAGENTA`, `255, 0, 255`) | Drive toward the saved world coordinates of a previously spotted target light when it is hidden behind obstacles. | `SUCCESS`: target visible within `0.06 m`; `FAILURE`: within `0.18 m` with no sighting (clears stale entry) or `5.0 s` stall; `RUNNING`: driving to saved coordinates. |
| `CSweepSearch` | **Spring Green** (`CColor(0, 230, 110)`) | Patrol quadrant, perimeter, and randomized vantage points across the arena to uncover hidden lights. | `SUCCESS`: target visible within `0.06 m`; `FAILURE`: `5.0 s` without progress toward current waypoint; `RUNNING`: searching waypoints. |
| `CWanderUnstick` | **Brown** (`CColor::BROWN`, `165, 42, 42`) | Walk for `3.5 s` toward open space to recover from geometric stalls or blocked waypoints. | `SUCCESS`: `3.5 s` walk finished (wrapped in `CForceFailure` to trigger retry); `FAILURE`: never; `RUNNING`: elapsed `< 3.5 s`. |
| `CHoldAtLight` | **Hot Pink** (`CColor(255, 105, 180)`) | Stand still `(0, 0)` within `0.12 m` of the current target light for `25` consecutive steps (`2.5 s` at `< 0.5 cm/s`). | `SUCCESS`: `25` consecutive still steps completed; `FAILURE`: distance `>= 0.12 m` or target unknown; `RUNNING`: holding still. |
| `CAdvanceTarget` | **Gold** (`CColor(255, 200, 100)`) | Advance `CurrentTargetIndex` to the next light in `m_vecOrder` while keeping wheels at `(0, 0)`. | `SUCCESS`: index incremented; `FAILURE`: index already past final light; `RUNNING`: never (single-step transition). |
| `CReturnHome` | **White** (`CColor::WHITE`, `255, 255, 255`) | Drive back to `Battery().Home()` after all three lights have been visited in order. | `SUCCESS`: within `0.10 m` of home; `FAILURE`: `4.5 s` driving stall without progress; `RUNNING`: driving home. |
| `CHoldAtHome` | **Teal** (`CColor(0, 160, 160)`) | Stand still `(0, 0)` within `0.13 m` of home for `25` consecutive steps (`2.5 s`) to finish the run. | `SUCCESS`: `25` consecutive still steps completed; `FAILURE`: distance `>= 0.13 m`; `RUNNING`: holding still at home. |

### Condition Nodes (Read-Only `const` Checks)

- `CNeedRecharge`: true when `CurrentTargetIndex < 3` and battery is below the distance-aware return threshold (or latched until `99%`, or topping up near the charger before a long known leg).
- `CIsAtCharger` / `CIsAtHome`: true within the `0.10 m` arrival radius (or within the `0.13-0.14 m` stationary hysteresis band).
- `CAllLightsVisited`: true when `CurrentTargetIndex >= 3`.
- `CIsAtTargetLight`: true when the current target light is visible within `0.06 m`.
- `CIsTargetVisible`: true when the camera sees a blob matching `m_vecOrder[CurrentTargetIndex].Color`.
- `CHasRememberedTargetPos`: true when the current target light's world coordinates were cached earlier (and not in temporary cooldown).
- `CIsObstacleBlocking`: true when front (`< 0.092 m`) or front-diagonal (`< 0.078 m`) rangefinders see an obstacle closer than the current goal.

## Sources Used

All code under `controllers/` was written in C++17 without external behavior-tree or robotics libraries, building on the course materials and starter workspace interfaces:

- **Course Tutorial 5 (Executive & Behavior Trees):** used the `Tick()` / `Halt()` node interface and `EStatus` (`SUCCESS`, `FAILURE`, `RUNNING`), `Sequence` / `Fallback` child-index memory, `ReactiveFallback` preemption, the `OnStart` / `OnStep` / `OnHalt` single-step leaf contract, optional decorators (`ReactiveSequence`, `Inverter`, `ForceFailure`, `RetryUntilSuccessful`), and combining attractive goal pull with soft obstacle repulsion in `nav::DriveTowardPoint`.
- **Course Tutorial 4 (Control, Positioning & Wall Following):** used closed-loop proportional heading steering from `CCI_PositioningSensor` quaternion yaw (`SignedNormalize()`) and the PD side-wall follower with in-place corner turning in `CAvoidObstacle`.
- **Course Tutorials 1-3 & Provided `ex2_ws` / ARGoS3 Interfaces:** differential-drive wheel kinematics, threshold hysteresis bands, ARGoS3 Pi-puck sensor/actuator headers, and the provided `sensors/battery.hpp` and `sensors/light_order.hpp` headers.
