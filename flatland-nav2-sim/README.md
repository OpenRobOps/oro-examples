# Flatland Nav2 robot in ORO

How to connect the [Flatland simulator](https://github.com/OpenRobOps/sim-flatland) to
[ORO](https://github.com/OpenRobOps/oro) and set ORO up for it: dashboards, data sources,
actions, statuses and incidents.

The simulator itself lives in [OpenRobOps/sim-flatland](https://github.com/OpenRobOps/sim-flatland):
a simulated diff-drive AMR in a 2D office, with Nav2, a battery with charging docks, a camera
and ROS diagnostics. This folder only holds the ORO side: the configuration in
[`oro-config/`](oro-config/) and the steps below.

Tested with sim-flatland `d70d78a`, ROS2 agent mode.

## What you need

- A running ORO instance (see the [ORO README](https://github.com/OpenRobOps/oro)) and an API key for it.
- The `oro` CLI: `pipx install oro-cli`.
- Docker and Docker Compose. For rviz, an X11 or Wayland desktop.

## Run it

1. Get the simulator (it builds Flatland from source, so clone with submodules):
   ```bash
   git clone --recurse-submodules https://github.com/OpenRobOps/sim-flatland.git
   cd sim-flatland
   ```
2. Point the ROS2 agent at your ORO:
   ```bash
   cp local/agent.env.sh.example local/agent.env.sh
   ```
   In `local/agent.env.sh`, set `INORBIT_KEY` to one of ORO's robot API keys, and `INORBIT_URL`
   to your ORO (for a local ORO: `http://localhost:3000/`). `INORBIT_ID` is the robot id (`flatland-ros2`).
3. Apply this example's ORO configuration, from this folder (`oro-examples/flatland-nav2-sim`):
   ```bash
   oro context add local --url http://localhost:3000/api --api-key <API_KEY>
   oro apply -f oro-config/config.yaml
   oro apply -f oro-config/maps.yaml
   oro apply -f oro-config/footprint.yaml
   oro apply -f oro-config/paths.yaml
   ```
4. Start the simulation with the agent, back in `sim-flatland`:
   ```bash
   xhost +local:docker
   COMPOSE_PROFILES=agent docker compose up
   ```
   `COMPOSE_PROFILES=agent` turns the agent on. Without it, only the simulator runs.
   Compose pulls the published simulator image. Add `--build` to build it from source instead.
   Headless (no rviz):
   ```bash
   COMPOSE_PROFILES=agent docker compose up -d agent
   docker compose run --rm flatland-nav2 --no-rviz
   ```
   See the sim-flatland README for more run modes.
5. In ORO, the robot `flatland-ros2` comes online. Open its **Welcome** dashboard.

## What you see in ORO

- **Navigation:** pose, the robot's map plus a rendered office map, laser, costmaps, Nav2's
  planned path, and the robot's real footprint.
- **Robot:** battery level, voltage and charging state, the camera, ROS diagnostics (`nav2Health`),
  and the last message the robot echoed.
- **Fleet:** statuses and incidents, for example low battery or a `WARNING`/`ERROR` message.
- **Teleop:** drive the robot from ORO (it publishes on `/cmd_vel`).

## Actions

| Group | Action | What it does |
|---|---|---|
| Dock | DOCK A, DOCK D, DOCK (NEAREST) | Drives to a charging zone and charges there |
| Battery | RESET, CHARGING, DISCHARGING | Refills the battery, or toggles charging |
| Message | HELLO, MESSAGE | The robot echoes the text back as the `echo` key-value |
| Message | WARNING, ERROR | Sets the message status, which raises an incident |
| Others (built into ORO) | CANCEL NAVIGATION, RESTART AGENT | Stops the current goal, restarts the agent |

The actions send commands on `/inorbit/custom_command`. You can send the same commands from
a shell in the simulator container, for example:

```bash
ros2 topic pub -t 1 -w 2 /inorbit/custom_command std_msgs/msg/String '{data: "dock=A"}'
```

## How the configuration works

See [`oro-config/README`](oro-config/README): what each file sets, and how to regenerate the
Welcome dashboard text after you edit the `welcome-*.md` files.

## Troubleshooting

- **`oro apply -f oro-config/maps.yaml` fails with 413:** ORO rejects API requests over 100 kB.
  This example embeds the 400 px map for that reason. sim-flatland's own config uses the 1600 px one.
- **Teleop in ORO doesn't move the robot:** re-apply `oro-config/config.yaml`. The teleop
  `ModuleState` must use `cmd_vel`.
- **Dashboards changed after running another example:** the examples share ORO object ids.
  Re-apply this folder's config when you switch.
- **The robot doesn't come online:** check `INORBIT_KEY` and `INORBIT_URL` in
  `sim-flatland/local/agent.env.sh`, and that you started with `COMPOSE_PROFILES=agent`.
