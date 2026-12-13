# docker

A development container with ROS 2 Jazzy, Gazebo Harmonic, Nav2, MoveIt 2 and the Python stack.

| File | Purpose |
| --- | --- |
| `Dockerfile` | Builds the image: ROS packages, a virtual environment with the project installed, and the colcon workspace |
| `docker-compose.yml` | Runs the small store headless with the web server, using the host network |

## Use it

From the repository root:

```bash
docker compose -f docker/docker-compose.yml build
```

```bash
docker compose -f docker/docker-compose.yml up
```

Then open http://127.0.0.1:8000/. `generated/` and `config/` are mounted from the host, so stores and
configuration changes persist. Set `OPENAISLE_ADMIN_TOKEN` in your environment to choose the admin token.

For an interactive shell:

```bash
docker compose -f docker/docker-compose.yml run --rm openaisle bash
```

The Gazebo GUI needs X11 or Wayland forwarding, which this setup doesn't configure; it runs headless.
