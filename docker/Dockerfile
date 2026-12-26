# ROS 2 Jazzy and everything trash_vision needs, for the Pi 5 on Debian 13.
# The code itself is not in the image: docker/run.sh mounts this repository
# and builds it, so editing robot.yaml needs no new image.
FROM ros:jazzy-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-colcon-common-extensions python3-pip python3-pytest \
        python3-gpiozero python3-lgpio python3-serial python3-smbus2 \
        python3-yaml python3-requests python3-numpy python3-opencv \
        ros-jazzy-rosbag2-storage-mcap i2c-tools \
    && rm -rf /var/lib/apt/lists/*

# Processor-only PyTorch (no graphics card on a Pi) and YOLO. The numpy and
# OpenCV limits keep the versions ROS Jazzy was built with.
# --ignore-installed: pip cannot replace packages that came from apt.
RUN pip install --no-cache-dir --break-system-packages --ignore-installed \
        --extra-index-url https://download.pytorch.org/whl/cpu \
        torch torchvision ultralytics ncnn "numpy<2" "opencv-python<4.12" \
        "setuptools<80"

ENV PYTHONDONTWRITEBYTECODE=1 GPIOZERO_PIN_FACTORY=lgpio
COPY entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
