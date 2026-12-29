FROM ros:humble
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-cv-bridge python3-opencv python3-yaml && rm -rf /var/lib/apt/lists/*
WORKDIR /project
