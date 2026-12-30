# Codespaces don't build this file. They download the finished image, which
# GitHub rebuilds when this file changes on Shared_CodeBase.
# See .github/workflows/codespace-image.yml.
FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        software-properties-common \
    && add-apt-repository -y universe \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
        bubblewrap \
        build-essential \
        git \
        nano \
        python3-colcon-common-extensions \
        python3-pil \
        python3-pip \
        python3-scipy \
        python3-venv \
        tmux \
    && rm -rf /var/lib/apt/lists/*

RUN rosdep init 2>/dev/null || true \
    && rosdep update

# Download and build the simulator now, so a new Codespace doesn't have to.
# Team packages are not built here. They come from each person's own branch, so
# only the ROS packages they depend on are installed.
COPY FoxGlove_Simulator_SetUp/setup_sim_ws.sh /tmp/setup/setup_sim_ws.sh
COPY custom_packages /tmp/setup/custom_packages
RUN bash -c 'set -e \
    && bash /tmp/setup/setup_sim_ws.sh \
    && source /opt/ros/humble/setup.bash \
    && cd "$HOME/sim_ws" \
    && rosdep install --from-paths src /tmp/setup/custom_packages --ignore-src \
        --rosdistro humble --skip-keys python3-scipy -y \
    && touch .prebuilt \
    && rm -rf /tmp/setup "$HOME/.cache/pip" /var/lib/apt/lists/*'

WORKDIR /workspaces/The_RoboRacer_Project
