FROM osrf/ros:humble-desktop
ARG USERNAME=dev
ARG USER_HOME=/home/dev
RUN apt-get update && apt-get install -y sudo clangd nlohmann-json3-dev python3-opencv \
      ros-humble-cv-bridge \
 && rm -rf /var/lib/apt/lists/*
# Separate layer, so adding it does not redownload everything above.
RUN apt-get update && apt-get install -y tmux bash-completion vim && rm -rf /var/lib/apt/lists/*
RUN useradd -u 1000 -d "$USER_HOME" -s /bin/bash "$USERNAME" \
 && mkdir -p "$USER_HOME/.vscode-server" && chown -R 1000:1000 "$USER_HOME" \
 && echo "$USERNAME ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/dev \
 && printf 'source /opt/ros/humble/setup.bash\n' >> /etc/bash.bashrc
