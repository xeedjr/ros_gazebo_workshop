# AGENTS.md

## Rules

- Run `xhost +local:` before starting the simulation container to grant X display access.
- Do not run commands on the host that are not related to the container.
- Do not modify files outside this folder.
- ALWAYS run the simulation in 3-D navigation mode (`nav2_3d:=true`) — the Nav2 2-D stack was removed (2026-12-30); this arg is what starts the true 3-D navigation stack (`path_planner_3d` + `nav_goal_node` + `planner_status_node` + `goal_bridge_node`). Start it with:

  ```bash
  SIM_LAUNCH_ARGS="rtabmap_gps:=true nav2_3d:=true" ./start_sim.sh
  ```

  Both arguments must be passed together: `start_sim.sh` replaces the whole `SIM_LAUNCH_ARGS` default (`rtabmap_gps:=true`) when given arguments, so `./start_sim.sh nav2_3d:=true` alone would silently drop SLAM GPS injection.

## Starting the simulation container

The simulation (ROS 2 Jazzy + Gazebo) runs in the `ros2_gazebo` service defined in `compose.sim.yaml`. Start it from the host using the provided script, which grants X display access and starts the container **attached** (no `-d`) so `build2.sh` output is streamed to the agent's console:

```bash
SIM_LAUNCH_ARGS="rtabmap_gps:=true nav2_3d:=true" ./start_sim.sh
```

To follow logs of an already-running stack:

```bash
docker compose -f compose.sim.yaml logs -f ros2_gazebo
```

Notes:

- The service entrypoint is `/root/data/project_ws/build2.sh`, which builds the workspace and launches the system. See `data/project_ws/AGENTS.md` for what `build2.sh` does and the single-instance rule.
- `stdin_open: true` and `tty: true` keep the entrypoint's output visible and unbuffered.
- Start exactly one instance at a time.

## Persistent named volumes

These named volumes preserve ROS 2 / Gazebo data across `docker compose` recreate/rebuild:

| Volume | Container path | Contents |
|---|---|---|
| `ros2_data` | `/root/.ros` | ROS 2 logs, CLI config |
| `gazebo_data` | `/root/.gz` | Gazebo Sim (Ignition) config, logs, downloaded models/worlds |
| `gazebo_classic_data` | `/root/.gazebo` | Gazebo Classic config/logs/models (if used) |

`./data` is bind-mounted to `/root/data` for live editing of the workspace source.
