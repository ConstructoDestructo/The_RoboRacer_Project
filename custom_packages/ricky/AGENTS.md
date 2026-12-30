# RoboRacer notes for Codex

This is ROS 2 Humble on Ubuntu 22.04 in WSL2. Edit code in this repo. The simulator workspace path `~/sim_ws/src/ricky` is a symlink to this folder.

Stay inside `custom_packages/ricky`. The rest of the repo is shared with the team.

## Packages

- `auto_emer_braking`: emergency braking using a predicted whole-car ghost footprint.
- `auto_wall_follower`: follows a right wall with PID control and bridges shallow wall recesses.
- `gap_follow`: reactive ghost-trajectory obstacle avoidance, with CRUISE and tight-gap THREAD modes.
- `gap_fill`: fills a LiDAR free-space grid, chooses an exit, and simulates a safe path through it.

Run only one driving node at a time. All of them publish to `/drive`, and there is no mux.
Use the simulator only. Never launch anything on the real car.

## Commands

From `custom_packages/ricky`, the commands used today were:

```bash
source ~/sim_ws_setup/setup_sim_env.sh
source ~/sim_ws/install/setup.bash
setsid -f ./launch_sim.sh </dev/null >/tmp/roboracer_simulator.log 2>&1
ros2 topic echo /scan --once
setsid -f bash -lc 'source "$HOME/sim_ws_setup/setup_sim_env.sh"; source "$HOME/sim_ws/install/setup.bash"; exec ros2 launch gap_follow levine_obs_launch.py' </dev/null >/tmp/roboracer_gap_follow.log 2>&1
```

The other verified planner command was `ros2 launch gap_fill levine_obs_launch.py`.
`ros2 topic echo /drive --once` verifies that a driving command is being published.

To build one package (not run today): `cd ~/sim_ws && colcon build --packages-select gap_follow`.
From `custom_packages/ricky`, run lap trials with `python3 gap_follow/scripts/lap_trial.py --runs 3`.

Today I stopped the follower with `kill -INT 9460 9490` (the launch and node PIDs). A complete stop command for every process was not run today; verify current PIDs before using `kill -INT`.

Commands that start ROS nodes, inspect live ROS topics, or build in `~/sim_ws` need approval to run outside the sandbox.

## Rules

- Keep the ghost-car design in `auto_emer_braking`.
- Real-car LiDAR offsets are guesses, and the steering limit still needs measuring.
- Do not run `scripts/update_sim.sh` or `scripts/link_custom_packages.sh`; they add a second link that makes colcon find duplicate packages.
- Read the comment at the top of a source file before changing it.
- Make small changes and explain them simply because I am a student. Show the diff before committing.
- Never force push.
