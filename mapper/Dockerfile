# RTAB-Map mapper for the truck's recordings (and later its live stream), on the NAS.
# ROS 2 lives only in this image; nothing ROS is installed on the host.
FROM ros:jazzy-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-rtabmap-ros ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-mcap ros-jazzy-tf2-ros \
      python3-numpy python3-pil procps \
    && rm -rf /var/lib/apt/lists/*
COPY runner.sh /usr/local/bin/mapper-runner
RUN chmod 755 /usr/local/bin/mapper-runner
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST HOME=/work/home PYTHONUNBUFFERED=1
CMD ["/usr/local/bin/mapper-runner"]
