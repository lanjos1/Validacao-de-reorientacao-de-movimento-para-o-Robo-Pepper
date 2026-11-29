#!/bin/bash
xhost +local:docker
docker run -it --rm \
  --name pepper_container \
  --net=host \
  --env="DISPLAY" \
  --env="QT_X11_NO_MITSHM=1" \
  --device /dev/dri \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v /home/ludmilanascimentodosanjos/Documents/Visao_Robotica/Final_Project/github_visao:/root/ws/src/pepper_robot \
  pepper_galactic_sim bash