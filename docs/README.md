# OpenAisle documentation

| Guide | Read it to |
| --- | --- |
| [Getting started](getting-started.md) | install OpenAisle, generate a store and run the first order |
| [Architecture](architecture.md) | understand how the packages fit together and how an order flows through them |
| [Configuration](configuration.md) | change the store, fleet, catalogue, perception and web settings |
| [Simulation](simulation.md) | run Gazebo, choose launch arguments, and understand what the robots do |
| [Web dashboard and API](web-dashboard.md) | use the storefront and operations dashboard, or call the REST API |
| [ROS interfaces](interfaces.md) | look up the messages, services, actions and topics |
| [Known issues](known-issues.md) | see what doesn't work yet and what's planned |
| [Troubleshooting](troubleshooting.md) | fix common setup and runtime problems |

Each source folder also has its own `README.md`:

- [`config/`](../config/README.md): configuration files and profiles
- [`src/`](../src/README.md): the ROS 2 packages, with a guide per package
- [`tests/`](../tests/README.md): unit, integration and simulation tests
- [`docker/`](../docker/README.md): development container

Screenshots used in the README live in [`images/`](images/).
