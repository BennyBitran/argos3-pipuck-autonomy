Submission date: 10.11.26 (23:59)
# Prerequisites
make sure argos3 is installed:
```sh
argos3 -q all
```
the expected output is a printout of all available plugins (there are a lot).
- if argos isn't installed - refer to https://github.com/OmriPer/pipuck_sim/blob/main/docs/installation.md
# Exercise Instructions
Write a controller that explores an arena full of obstacles for 5 minutes, without touching anything.

The more of the arena the robot visits, the better. The robot does not know where the obstacles are, and it does not know where it is.

The referee (the loop functions in the workspace) splits the arena into 16 x 16 cells of 25 cm. A cell counts as visited when the center of the robot has been inside it. Cells under an obstacle don't count.

A touch is counted once, however long it lasts. Scores will be deducted for each touch.

## The world
- The arena is always 4 m x 4 m, centered at (0, 0), with walls around it. Inside there are obstacles: boxes and walls.
- The robot starts at a random free place, facing a random direction.
- The obstacles and the start are different in the test setup. **Don't hard-code** any of them.
- The robot has 5 minutes of simulated time.
## Sensors
- **Rangefinders**: 8 of them around the robot, seeing up to 20 cm. They are **noisy**: every reading is the true distance plus Gaussian noise with a standard deviation of 1 cm, like CarefulBot in Tutorial 3.
  - Read them **only** through `m_pcNoisy->Distance(label)` (see `sensors/noisy_rangefinders.hpp`, which also shows which label is where). Don't read `m_pcRangefinders` directly.
- **The clock**: `m_pcSystem->GetTime()`, in seconds.
- There is **no positioning sensor** and no camera. Don't add sensors to the `.argos` file.
## Controller Design
- A **finite state machine**, as in Tutorial 3: an `enum` of states, and a member variable holding the current state.
- Each state lights the LEDs in **its own color**. Two states never share a color. List your states and their colors in your README.
- The rangefinder readings are noisy, so **filter them**. Otherwise your FSM will flicker between states.



# Work Space Structure
The `ex1_ws` Repository - https://github.com/OmriPer/ex1_ws
contains 4 directories:
- **`controllers/`**: Contains the source code for robot controllers.
- **`experiments/`**: Contains the `.argos` XML configuration files for simulations.
- **`loop_functions/`**: Contains the referee, and the code that draws the visited cells.
- **`sensors/`**: Contains the noisy rangefinders.

You only need to write your code under the `controllers/` directory. \
**Don't modify** any other directory - so your setup is identical to the test setup.
# Rules
1. Make sure your code is tidy and well-documented.
2. Make sure your ID is written at the top of any file you modify.
3. Name any source you used in your README file.
# Files to submit
1. You should submit your project in the same structure as `ex1_ws` (*zipped*).
2. Add a README file with your ID, your states and their LED colors, and a list of any external source you used.
3. **Do not submit any executable files, or any files that can be regenerated** (for example the `build/` directory).
# Self Test
For self-examination you can:
1. compile your workspace
`./compile_ws.sh`
2. run the two example arenas
`argos3 -c experiments/config1a.argos`
`argos3 -c experiments/config1b.argos`
- if this process fails, it will probably fail in the test environment as well.

The experiment stops by itself after 5 minutes of simulated time. The referee then prints the result in the ARGoS log window.

The window draws every visited cell in green, and a red ring wherever the robot touched something.

To start somewhere else, change `random_seed` at the top of the `.argos` file. Your controller will be tested with several seeds, in arenas you have not seen.
# Grading
| Part | Weight |
|---|---|
| Never touches anything, in every test run | 30% |
| Average score over the test runs: full marks for full coverage, proportionally less below | 40% |
| A finite state machine with a filtered rangefinder reading, and a different LED color in every state | 20% |
| Tidy and documented code, and a README | 10% |

The referee counts the visited cells and the touches. The FSM, the filter and the LED colors are checked manually, from your code and from the robot in the simulator.
