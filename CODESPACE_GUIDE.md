# F1TENTH Simulator: GitHub Codespaces Guide

This guide explains how to run the F1TENTH simulator in GitHub Codespaces and view it in Foxglove.

Codespaces runs the ROS 2 simulator in the cloud, so teammates do not need a powerful computer or a local ROS 2 installation.

## 1. Prepare your branch and package before creating a Codespace

If you are adding or testing your own ROS 2 package, prepare it before creating the Codespace. This makes sure the Codespace starts with your package already available.

Follow [TEAM_PACKAGE_UPLOAD.md](TEAM_PACKAGE_UPLOAD.md) for the beginner-friendly GitHub Desktop instructions:

1. Install and sign in to GitHub Desktop.
2. Clone `The_RoboRacer_Project`.
3. Switch to the `Shared_CodeBase` branch.
4. Create a personal branch, such as `ricardo-controller` or `marcos-controller`.
5. Copy the complete package folder into:

   ```text
   custom_packages/<your-name>/<package-name>/
   ```

6. Commit the package to your personal branch.
7. Publish the branch to GitHub.

Do not commit personal package work directly to `Shared_CodeBase`. You can create a pull request into `Shared_CodeBase` after testing the package.

## 2. Create the Codespace

1. Open the repository on GitHub.
2. Select the branch you want to use:
   - Use your personal branch if you want to test your own package.
   - Use `Shared_CodeBase` if you only want the shared simulator without unmerged personal work.
3. Select **Code → Codespaces → Create codespace on `<selected branch>`**.
4. Wait for the Codespace container to finish building.

The first setup can take several minutes. It creates the ROS workspace, installs the F1TENTH packages, installs dependencies, and builds the workspace.

The Codespace image includes `nano`, Pillow, SciPy, and the ROS build tools. The setup also installs `colcon` inside the simulator's Python virtual environment, pins the ROS-compatible `EmPy` version, and builds the Python ROS executables with the same environment as `f1tenth_gym`.

## 3. Ignore the startup warning

After the Codespace opens, you may see a message similar to:

```text
The workspace has not been built yet.
Run setup_sim_ws.sh first.
```

If the Codespace creation log says **Workspace setup complete** and **Codespace setup complete**, this warning can be ignored. It is caused by the shell checking the environment before the first-time workspace setup has completely finished.

Do not run the workspace setup again unless the setup actually failed or `$HOME/sim_ws` was deleted.

## 4. Launch the simulator

Each new terminal shows a menu of commands. Type one and press `Enter`:

| Command | What it does |
| --- | --- |
| `sim` | Starts the simulator and opens Foxglove in your browser |
| `foxglove` | Opens Foxglove again, if you closed it or it did not open |
| `Ctrl+C` | Stops the simulator, in the terminal where it is running |
| `codex` | Starts Codex, OpenAI's coding assistant |
| `claude` | Starts Claude Code, Anthropic's coding assistant |
| `menu` | Shows the list again |

Keep the simulator's terminal open while you use it. Sign in to Codex or Claude Code with your own account.

`sim` runs `./launch_sim.sh` from the repository root, so you can still use that instead. The simulator publishes its data through port `8765`.

## 5. Open Foxglove

Foxglove opens in your browser by itself once the simulator is ready, already connected. If VS Code asks to open the website, choose **Open**. To skip that question next time, choose **Configure Trusted Domains** and trust `https://app.foxglove.dev`. Sign in with a free Foxglove account if it asks.

If nothing opens, type `foxglove` in a second terminal, or hold `Ctrl` (`Cmd` on a Mac) and click the link under **SIMULATOR READY**. Your browser may also be blocking the pop-up.

The link belongs to your Codespace, so use the one in your own terminal. While the port is public, anyone who has the link can see and control your simulator, so don't post it publicly.

### If the link does not connect

1. Check that `./launch_sim.sh` is still running.
2. Open the **Ports** panel, right-click port `8765`, and set **Port Visibility** to **Public**.
3. Click the link again.

To connect by hand, copy the port's **Forwarded Address**, change `https://` to `wss://`, and paste it into **Open connection → Foxglove WebSocket**. Do not use `ws://localhost:8765` in a Codespace.

## 6. Load the visualization layout (first time only)

The layout shows the map, the cars, and the simulator topics.

1. Open the [layout file](https://raw.githubusercontent.com/f1tenth/f1tenth_gym_ros/dev-humble/config/foxglove/gym_bridge_foxglove.json) and save it to your computer as a `.json` file.
2. In Foxglove, open the **Layouts** menu and import that file.

## 7. Run additional ROS commands

Open a second terminal in the Codespace. Prepare the ROS environment with:

```bash
source "$HOME/sim_ws_setup/setup_sim_env.sh"
```

You can then run other ROS 2 nodes or controllers in that terminal. Leave the terminal running `./launch_sim.sh` open.

## 8. Add and run custom team packages

### What is a package directory?

A package directory is simply a folder containing one ROS 2 program. It keeps the files for one controller together.

For example, a wall-following package might look like this:

```text
custom_packages/ricardo/wall_follow/
├── package.xml       # Describes the ROS package
├── CMakeLists.txt    # Tells ROS 2 how to build the C++ code
└── src/
    └── wall_node.cpp # The actual controller code
```

Each teammate should use their own folder so people do not accidentally edit the same files. For example:

```text
custom_packages/
├── marcos/wall_follow/
├── aaron/safety_controller/
├── brendan/lidar_controller/
└── ricardo/wall_follow/
```

The first folder identifies the teammate. The second folder identifies the ROS package. Do not put multiple people’s source files into one package unless you are intentionally working together on that package.

The package does not need to contain a prebuilt executable. Teammates commit the source code, `package.xml`, and the appropriate build files. The Codespace compiles the executable when `colcon build` runs. Do not commit the generated `build/`, `install/`, or `log/` directories.

### What is a Git branch?

A branch is a separate version of the repository. It lets one person work on changes without immediately changing the shared branch used by everyone else.

Think of it this way:

```text
Shared_CodeBase       # Stable shared version
├── marcos-controller
├── aaron-controller
├── brendan-controller
└── ricardo-controller
```

Each teammate should create their own branch from `Shared_CodeBase`, create their package folder there, and make changes on that branch.

### Beginner workflow

1. On GitHub, open the repository and select the `Shared_CodeBase` branch.
2. Select the branch menu, type your name followed by `-controller`, and create the new branch. For example:

   ```text
   marcos-controller
   ```

3. Create your package inside:

   ```text
   custom_packages/your-name/your-package-name/
   ```

4. Commit your changes to your branch.
5. When your code is ready to share, create a pull request asking to merge your branch into `Shared_CodeBase`.

If someone is only testing code and does not need to share changes yet, they can work in their own branch without creating a pull request.

### Commit and push changes from the Codespace

You can save your work to GitHub directly from the Codespace. Always confirm that you are on your personal branch before committing:

```bash
cd /workspaces/The_RoboRacer_Project
git status
git branch --show-current
```

The branch name should be your personal branch, such as `ricardo-controller` or `marcos-controller`. Do not commit personal work directly to `Shared_CodeBase`.

Stage only the files you intentionally changed. For example, to commit one package:

```bash
git add custom_packages/YOUR_NAME/YOUR_PACKAGE/
```

Replace `YOUR_NAME` and `YOUR_PACKAGE` with the actual directory names. You can stage several specific paths if needed:

```bash
git add custom_packages/YOUR_NAME/YOUR_PACKAGE/ simulation/config/sim.yaml
```

Review what will be committed:

```bash
git status
git diff --cached --stat
```

Create the commit:

```bash
git commit -m "Add or update YOUR package"
```

Push the branch to GitHub. Use this the first time you push a new branch:

```bash
git push -u origin YOUR_PERSONAL_BRANCH
```

Replace `YOUR_PERSONAL_BRANCH` with the actual branch name. For later commits on the same branch, use:

```bash
git push
```

After pushing, open GitHub and create a pull request from your personal branch into `Shared_CodeBase`. The pull request allows the team to review and test your changes before they become part of the shared simulator.

Do not use `git add .` unless you have reviewed every changed and untracked file. It can include unrelated files, generated files, or temporary experiments.

The Codespace links `custom_packages` into `$HOME/sim_ws/src/custom_packages` during setup. After adding a package, rebuild the workspace:

```bash
cd "$HOME/sim_ws"
source /opt/ros/humble/setup.bash
source "$HOME/sim_ws/.venv/bin/activate"
"$HOME/sim_ws/.venv/bin/colcon" build --symlink-install
source install/local_setup.bash
```

The package source remains in the repository under `custom_packages/`. The generated build files are kept inside the Codespace at:

```text
$HOME/sim_ws/build/    # intermediate compilation files
$HOME/sim_ws/install/  # installed ROS packages and executables
$HOME/sim_ws/log/      # build and test logs
```

These generated directories are not committed to GitHub. Every Codespace creates its own copies when `colcon build` runs.

Run a package from a second terminal:

```bash
ros2 run PACKAGE_NAME EXECUTABLE_NAME
```

The simulator can remain running in the first terminal while each teammate runs a different controller in their own terminal.

### Test another teammate's package safely

There are two situations:

1. The package has already been merged into `Shared_CodeBase`.
2. The package is still on the teammate's personal branch.

The safest option for an unmerged package is to create a separate Codespace from the teammate's branch. This keeps your current branch and your own package unchanged.

#### Test a package already merged into `Shared_CodeBase`

Stop the simulator first if it is running by pressing `Ctrl+C`. Then run:

```bash
cd /workspaces/The_RoboRacer_Project
git switch Shared_CodeBase
git pull --ff-only origin Shared_CodeBase
./scripts/update_sim.sh
```

The update script pulls the shared source, links `custom_packages` into the ROS workspace, installs missing dependencies, and rebuilds the workspace.

Check that ROS can find the package:

```bash
source "$HOME/sim_ws_setup/setup_sim_env.sh"
ros2 pkg list | grep <package-name>
ros2 pkg executables <package-name>
```

Then start the simulator in one terminal:

```bash
./launch_sim.sh
```

Use a second terminal to run the teammate's node:

```bash
source "$HOME/sim_ws_setup/setup_sim_env.sh"
ros2 run <package-name> <executable-name>
```

#### Test a package that has not been merged

The recommended method is:

1. Open the repository on GitHub.
2. Select the teammate's personal branch.
3. Choose **Code → Codespaces → Create codespace on `<teammate-branch>`**.
4. Wait for the Codespace setup to finish.
5. Run:

   ```bash
   cd /workspaces/The_RoboRacer_Project
   ./scripts/update_sim.sh
   ```

6. Start the simulator with `./launch_sim.sh`.
7. Run the teammate's executable from a second terminal.

This tests the package exactly as it exists on the teammate's branch without switching your own branch.

#### Test another branch in an existing Codespace

Only use this method when the simulator is stopped and the working tree is clean:

```bash
cd /workspaces/The_RoboRacer_Project
git status
```

If `git status` shows changed files, commit them or save them elsewhere before continuing. Then run:

```bash
git fetch origin
git switch <teammate-branch-name>
./scripts/update_sim.sh
```

After testing, return to the shared branch:

```bash
git switch Shared_CodeBase
git pull --ff-only origin Shared_CodeBase
./scripts/update_sim.sh
```

Do not use `git reset --hard` to clean up a branch. It can permanently delete uncommitted work.

#### Test a package without switching your current branch

Create a temporary branch from `Shared_CodeBase`:

```bash
git fetch origin
git switch Shared_CodeBase
git switch -c test-teammate-package
```

Copy only the teammate's package into the temporary branch:

```bash
git restore --source=origin/<teammate-branch-name> -- \
    custom_packages/<teammate-name>/<package-name>
```

Build and test it:

```bash
./scripts/update_sim.sh
./launch_sim.sh
```

When finished, stop the simulator and delete the temporary branch:

```bash
git switch Shared_CodeBase
git branch -D test-teammate-package
```

Do not push the temporary branch unless you intentionally want to save it.

#### After a successful test

The teammate should create a pull request from their personal branch into `Shared_CodeBase`. After the pull request is reviewed and merged, update an existing Codespace with:

```bash
git switch Shared_CodeBase
git pull --ff-only origin Shared_CodeBase
./scripts/update_sim.sh
```

The package source is stored in the repository under `custom_packages/`. Generated build files are stored only inside the Codespace:

```text
$HOME/sim_ws/build/    # intermediate compilation files
$HOME/sim_ws/install/  # installed ROS packages and executables
$HOME/sim_ws/log/      # build and test logs
```

Never commit `build/`, `install/`, or `log/` to GitHub.

For beginner-friendly instructions on copying a complete package with all of its folders, see [TEAM_PACKAGE_UPLOAD.md](TEAM_PACKAGE_UPLOAD.md).

## 9. Change the simulator map

New Codespaces use the team configuration in this repository, so everyone starts on the same map. It is stored at:

```text
simulation/config/sim.yaml
```

The standard maps already included with the F1TENTH simulator include:

```text
maps/levine
maps/Spielberg
maps/blank
maps/levine_blocked
maps/levine_obs
```

To change the shared default map, edit the repository configuration:

```bash
nano simulation/config/sim.yaml
```

Change the `map_path` value, for example:

```yaml
map_path: 'maps/Spielberg'
```

Commit and publish the change, then rebuild:

```bash
git add simulation/config/sim.yaml
git commit -m "Change simulator map"
git push
./scripts/update_sim.sh
./launch_sim.sh
```

The update script copies the repository configuration into the generated ROS workspace before building it.

For a temporary personal test, you may edit the generated file directly:

```bash
nano "$HOME/sim_ws/src/f1tenth_gym_ros/config/sim.yaml"
```

Then rebuild with the virtual-environment `colcon`:

```bash
cd "$HOME/sim_ws"
source /opt/ros/humble/setup.bash
source "$HOME/sim_ws/.venv/bin/activate"
"$HOME/sim_ws/.venv/bin/colcon" build \
    --packages-select f1tenth_gym_ros \
    --symlink-install
source install/local_setup.bash
```

Do not run `./scripts/update_sim.sh` after a temporary edit, because it will copy the repository configuration over it.

## 10. Update an existing Codespace

When new changes are merged into `Shared_CodeBase`, each teammate must update their own Codespace. Stop the simulator first:

```text
Ctrl+C
```

Then check for unsaved work:

```bash
cd /workspaces/The_RoboRacer_Project
git status
```

Do not switch branches if `git status` shows uncommitted changes. Commit or save those changes first.

### If using `Shared_CodeBase` directly

```bash
git fetch origin
git switch Shared_CodeBase
git pull --ff-only origin Shared_CodeBase
```

### If using a personal branch

Keep the personal branch, but merge the newest shared changes into it:

```bash
git fetch origin
git switch YOUR_PERSONAL_BRANCH
git merge origin/Shared_CodeBase
```

Replace `YOUR_PERSONAL_BRANCH` with the actual branch name, such as `marcos-controller` or `ricardo-controller`.

If Git reports a merge conflict, do not use `git reset --hard`. Stop and resolve the conflict before continuing.

### Rebuild when needed

If the update only changed Markdown documentation, no rebuild is required.

If the update changed packages, setup scripts, simulator configuration, or maps, run:

```bash
./scripts/update_sim.sh
```

The update script links the custom packages, applies the repository simulator configuration, installs `f1tenth_gym` and the virtual-environment build tools, installs new ROS dependencies, and rebuilds the workspace with the virtual environment's `colcon`.

After the update finishes, launch the simulator normally:

```bash
./launch_sim.sh
```

## 11. Stop the simulator and Codespace

To stop the simulator, press:

```text
Ctrl + C
```

When finished, stop the Codespace from GitHub so it does not continue consuming Codespaces usage.

## Troubleshooting

### The simulator says that the workspace has not been built

First check whether the setup succeeded. If the creation log contains:

```text
Workspace setup complete.
Codespace setup complete.
```

run:

```bash
./launch_sim.sh
```

If the setup failed, run:

```bash
"$HOME/sim_ws_setup/setup_sim_ws.sh"
```

### Foxglove shows no connection

Confirm all of the following:

- `./launch_sim.sh` is still running.
- Port `8765` appears in the Ports panel.
- The forwarded address uses `wss://` in Foxglove.
- The port visibility allows Foxglove to reach it.
- You are not using `ws://localhost:8765`.

### Keyboard control feels delayed

The simulator is running remotely, so keyboard commands travel through the Codespaces connection. This delay is expected. Codespaces is best for building and testing ROS 2 controllers; local simulation is better for precise manual driving.

### RViz does not open

RViz requires graphical display forwarding and is not the recommended Codespaces workflow. Use Foxglove for visualization.

