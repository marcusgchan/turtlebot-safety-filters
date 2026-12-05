## Introduction

The following instructions uses podman to create a distrobox environmnet with a docker image for ros development. Docker should also work. You can update these values in the dockerfile depending on the turtlebot you are using:

```dockerfile
ENV TURTLEBOT3_MODEL=burger
ENV ROS_DOMAIN_ID=32
```

## Build the image

Podman:

```sh
podman build -t ros-env:humble .
```

## Create the distrobox container

```sh
distrobox create --name ros-environment --image ros-env:humble
```

## Enter the container

```sh
distrobox enter ros-env
```

Every interactive shell automatically sources `/opt/ros/humble/setup.bash`.
