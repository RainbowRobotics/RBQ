FROM ros:humble

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]
WORKDIR /workspace/ros2

# colcon + rosdep + CycloneDDS RMW (matches docs/software/sdk/ros/quick-start.md).
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-colcon-common-extensions python3-rosdep \
        ros-humble-rmw-cyclonedds-cpp ros-humble-cyclonedds \
    && rm -rf /var/lib/apt/lists/*

# Resolve and install the workspace's package dependencies.
# Context is rbq_sdk/ (run.bash): rbq_client builds on the C++ SDK's own SportClient/ArmClient headers.
COPY ros2/src/ /workspace/ros2/src/
COPY cpp/rbq_sdk_cpp/include/ /workspace/cpp/rbq_sdk_cpp/include/
RUN apt-get update \
    && rosdep update \
    && rosdep install --from-paths src -y --ignore-src \
    && rm -rf /var/lib/apt/lists/*

# Build the colcon workspace; a failed build fails the image build.
RUN source /opt/ros/humble/setup.bash \
    && colcon build --symlink-install \
    && colcon test --packages-select rbq_client --event-handlers console_direct+ --return-code-on-test-failure
