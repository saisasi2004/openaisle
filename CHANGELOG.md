# Changelog

All notable changes to OpenAisle are recorded here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the project uses
[semantic versioning](https://semver.org/) from 1.0 onward.

## [Unreleased]

### Added

- Open-source project files: Apache-2.0 `LICENSE`, `NOTICE`, `CONTRIBUTING.md`, `CODE_OF_CONDUCT.md`,
  `SECURITY.md`, `CITATION.cff`, issue and pull request templates, a test workflow, guides in `docs/`
  and a `README.md` in every folder.

## [0.2.0] - 2026-12-13

### Added

- Lightweight on-board robot stack (`openaisle_robot`): scan-matching localisation with marker
  corrections, lane-aware path following, URDF kinematics, pick, place and observe action servers.
- Real Clearpath Husky A200 and UR5 meshes; detailed fixed angled dual tool (jaw gripper and suction).
- Default store of 10 double-sided racks (600 cubbies) with 4 GooseBots.
- Live camera feeds for every robot in the operations dashboard (forward camera and wrist RGB-D camera).
- Collision checking of arm moves against the robot body, the tote, the mapped racks and a held item.
- Placement verification: the simulator confirms the tool is clear after release, and the depth camera
  must see the tote compartment's covered area grow.
- Drive acceleration limits, so items stay in the tote.

### Changed

- Stock is kept on the racks only by default (no restocking bins, no automatic replenishment).
- One admin token per user, shared by every generated store.
- Staging spots sit a turning radius away from rack ends.
- The orchestrator holds goals until a robot's servers are up instead of failing the task.

### Fixed

- The arm no longer sweeps through shelves when moving between poses.
- Items are lowered to just above the compartment contents instead of being dropped from above the rim.

## [0.1.0]

- First version: configuration-driven store generator (AisleBuilder), orchestrator, analytics and web
  storefront and dashboard.
