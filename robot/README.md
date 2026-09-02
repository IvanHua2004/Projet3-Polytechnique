# ROS 2 Dev Container

ROS 2 Humble + RViz2 + Gazebo Ignition Fortress, running in a VS Code Dev Container with GUI support.

## Requirements

- Docker
- VS Code + Dev Containers extension
- Linux host with X11 (for GUI apps)

## First time setup

1. Open this folder in VS Code.
2. `Ctrl+Shift+P` → **Dev Containers: Reopen in Container**. This builds the image and installs everything (ROS tools, RViz2, Gazebo).
3. On your **host** (not inside the container), run:
   ```bash
   xhost +local:
   ```
   Needed for GUI apps (RViz2, Gazebo) to display on your screen. You have to re-run this after every host reboot.

## Every day use

Open the folder in VS Code, it reconnects to the existing container automatically. Terminal → New Terminal gives you a shell inside the container, ROS is sourced automatically.

```bash
rviz2                 # test RViz2
ign gazebo            # test Gazebo
```

If Gazebo hangs on "not responding," re-run `xhost +local:` on the host — it resets on reboot.

## Rebuilding

After changing the Dockerfile or devcontainer.json:
`Ctrl+Shift+P` → **Dev Containers: Rebuild Container** (or **Rebuild Without Cache** if something's stuck).

## Notes

- Workspace is bind-mounted from your host into `/home/ws`, edits are shared both ways.
- ROS is auto-sourced on every new shell via `.bashrc` (added in the Dockerfile), no need to `source /opt/ros/.../setup.bash` manually.
- `GZ_IP` / `IGN_IP` are set to `127.0.0.1` in `containerEnv` — without this, Gazebo's server and GUI can't find each other inside the container and it hangs on startup.
- `postCreateCommand` runs `rosdep update/install` and fixes ownership on the mounted workspace after each container creation.
- GPU: tested on AMD integrated graphics via `/dev/dri` passthrough. For NVIDIA GPUs you'll additionally need the NVIDIA Container Toolkit and `--gpus=all` in `runArgs`.

## Troubleshooting

| Problem | Fix |
|---|---|
| `rviz2`: "could not connect to display" | Run `xhost +local:` on host |
| Gazebo: GUI opens but hangs when loading a world | Run `xhost +local:` on host; also check `GZ_IP`/`IGN_IP` are set |
| `postCreateCommand` fails: `rosdep: command not found` | Rebuild without cache, make sure Dockerfile installs `python3-rosdep` |
| VS Code Server download fails (SHA mismatch) | Rebuild container, or delete `~/.vscode-server` and retry |