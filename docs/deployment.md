# Deploy the headless warehouse in Docker

This image runs the ROS 2 Jazzy simulation with the landmark map, Nav2, scan monitor, velocity gate and pose search. The default starts the navigation stack and waits for a mission. It runs as the unprivileged `robot` user. A normal Docker bridge and software rendering are sufficient for the tested Linux setup. No host networking, hardware devices or external ROS graph are needed.

## Start and inspect

From the repository root, build locally and give the container a name.

```bash
docker build -t aisleops:jazzy .
docker run -d --name warehouse --shm-size=512m aisleops:jazzy
docker logs -f warehouse
```

Wait for `Nav2 lifecycle active`. Exit the log viewer with Ctrl+C. The entrypoint sources both ROS and the compiled workspace. Use it explicitly for new shells started by Docker exec.

```bash
docker exec warehouse docker/entrypoint.sh ros2 topic echo /aisleops/localization/runtime --once
docker exec warehouse docker/entrypoint.sh ros2 topic echo /aisleops/localization/gate_state --once
```

The gate must report `OPEN` before starting the delivery. The command below sends a simulated mission inside this container.

```bash
docker exec -it warehouse docker/entrypoint.sh ros2 run aisleops_mission delivery_mission \
    --ros-args -r __ns:=/aisleops -r /clock:=/aisleops/clock \
    -p use_sim_time:=true -p recover_localization:=true
```

If the mission reaches a terminal hold, inspect its reason before ending the session. Stop the mission client before stopping the warehouse.

## Stop and check

```bash
docker stop -t 30 warehouse
docker logs warehouse 2>&1 | grep -E 'Nav2 shutdown|collision_monitor-[0-9]+\]: process has'
docker inspect -f '{{.State.ExitCode}}' warehouse
docker rm warehouse
```

The supervisor asks the lifecycle manager to shut down before signalling the launch owner. Look for `Nav2 shutdown: acknowledged`, a clean exit for `collision_monitor` and container status 0. The node log matters because the container exit alone cannot certify every child process. Stopping during initial bring-up can yield an unavailable lifecycle service.

## Test without a persistent container

```bash
docker run --rm --shm-size=512m aisleops:jazzy bash scripts/check.sh
docker run --rm --shm-size=512m aisleops:jazzy /usr/bin/python3 scripts/smoke.py --warehouse
```

The [image workflow](../.github/workflows/container.yml) builds the image, runs these checks, and starts and stops the default stack. The [verified run](https://github.com/David-Trinh-05/aisleops-amr/actions/runs/49996362641) used GitHub-hosted Ubuntu 24.04. The workflow does not publish an image. The Jazzy base tag and apt packages can change between builds. Run the full paired benchmark from a Git checkout so its source fingerprint can be computed.
