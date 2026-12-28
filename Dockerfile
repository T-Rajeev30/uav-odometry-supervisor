FROM ros:noetic-ros-base-focal
WORKDIR /submission
COPY . .
RUN chmod -R a+rX . && ./setup.sh
ENTRYPOINT ["/submission/run.sh"]
