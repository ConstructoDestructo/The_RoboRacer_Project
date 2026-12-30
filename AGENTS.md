# RoboRacer project notes for coding assistants

A student team builds driving code for a 1/10-scale autonomous car (F1TENTH/RoboRacer) and tests it in a simulator. ROS 2 Humble on Ubuntu 22.04. Many teammates are beginners, so explain changes simply.

## Where you are

Run `echo $CODESPACES`. If it prints `true`, you are in the team's GitHub Codespace and this file describes your setup. Otherwise you are on someone's own computer: the repo is usually `~/The_RoboRacer_Project`, and links or paths may differ, so check before you use them.

Also read `custom_packages/<name>/AGENTS.md` if the person has one. Its rules apply in their folder, but it may describe their own computer. In a Codespace, use the paths in this file.

## Two folders matter

| Path in a Codespace | What it is |
| --- | --- |
| `/workspaces/The_RoboRacer_Project` | This git repo. Edit code here. |
| `~/sim_ws` | The ROS workspace, where code is built and run. Not in git, and reset by a container rebuild. |

`~/sim_ws/src/custom_packages` is a link to this repo's `custom_packages`, so there is one copy of the code. Deleting a file through the link deletes the real one. Never copy packages into `~/sim_ws/src`, because colcon stops when it finds the same package twice.

## In this repo

- `custom_packages/<name>/<package>/`: each teammate's ROS packages
- `simulation/config/sim.yaml`: the team's simulator settings, including the map
- `launch_sim.sh`: starts the simulator
- `scripts/`: the terminal menu, the Foxglove link, and workspace helpers
- `.devcontainer/`: how the Codespace is set up. It starts from a ready-made image that GitHub builds from `.github/workflows/codespace-image.yml`
- `CODESPACE_GUIDE.md`: the full guide for people

The simulator itself is in `~/sim_ws/src/f1tenth_gym_ros`. It is another project's code, so don't change its source.

## Commands

Load ROS in every new shell first. Without it, `ros2` and `colcon` won't work properly:

```bash
source ~/sim_ws_setup/setup_sim_env.sh
```

Build one package. Always build from `~/sim_ws`, never from the repo:

```bash
cd ~/sim_ws && colcon build --symlink-install --packages-select PACKAGE
source install/local_setup.bash
```

Start the simulator in the background. People type `sim`, but that command only exists in their own terminals:

```bash
cd /workspaces/The_RoboRacer_Project
FOXGLOVE_AUTO_OPEN=no ./launch_sim.sh > /tmp/sim.log 2>&1 &
timeout 60 ros2 topic echo --once /scan    # prints a scan when it is ready
```

Run a node with `ros2 run PACKAGE EXECUTABLE` or `ros2 launch PACKAGE FILE`. `ros2 pkg executables PACKAGE` lists the names.

If your sandbox blocks ROS from talking between processes, ask to run these commands outside it. Don't turn the sandbox off.

## How the pieces talk

- `/scan`: LiDAR, from the simulator
- `/ego_racecar/odom`: the car's speed and position, from the simulator
- `/ego_racecar/collision`: true while the car is touching something, so it can clear again after a crash
- `/drive`: steering and speed commands, from your node

Every driving node publishes to `/drive` and nothing picks a winner. Run only one at a time. An emergency-braking node can't be relied on to override a planner yet.

## The map

The team's settings are in `simulation/config/sim.yaml`, and new Codespaces start with them. The simulator reads its own copy, so stop it and apply the file again after you change it:

```bash
bash /workspaces/The_RoboRacer_Project/scripts/apply_sim_config.sh
```

This prints the active map. Everyone shares `sim.yaml`, so ask before committing a change to it.

## Testing many settings

`custom_packages/ricky/gap_follow/scripts/lap_trial.py` times laps. It resets the car and starts the planner itself, so have the simulator running and no planner. It is written for the `levine_obs` map, so check the map first.

```bash
cd /workspaces/The_RoboRacer_Project
python3 custom_packages/ricky/gap_follow/scripts/lap_trial.py --runs 3 --log /tmp/trials.jsonl max_speed=3.5
```

- `name=value` changes a planner setting for that test only. Use `--exe PACKAGE/EXECUTABLE` for another planner.
- Use `--log` as shown. The default log is a file in git.
- Change one setting at a time, do at least 3 runs each, and compare with the unchanged settings. Lap times vary between runs.
- Report collisions and timeouts, not only the fastest lap.
- Before a long set of tests, say how many runs there are and about how long they will take. A Codespace stops after a period with no activity, so save results as you go.

## Rules

- Use the simulator only. Never start anything on a real car.
- Work on the person's own branch, never directly on `Shared_CodeBase`.
- Edit only that person's folder in `custom_packages` unless they ask for something else. The rest is shared.
- Read a file's top comment before you change it.
- Make small changes and show the diff before committing. Stage only the files you changed.
- Never force push, and never commit passwords, tokens, or `build/`, `install/` or `log/`.
- Stop only the processes you started.
