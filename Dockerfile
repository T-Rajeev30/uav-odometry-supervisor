FROM ros:noetic-ros-base-focal
WORKDIR /submission
COPY . .
RUN ./setup.sh
ENTRYPOINT ["/submission/run.sh"]
