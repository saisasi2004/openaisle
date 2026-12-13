# Security policy

OpenAisle is a simulation and research project. It is not designed or certified to control physical
robots, and its software emergency stop is **not** a safety-rated stop. Don't connect it to real
hardware without a separate safety engineering effort (hardware e-stops, protective stops, speed and
separation monitoring).

## Supported versions

Only the latest commit on `main` receives fixes.

## What counts as a security issue

- Bypassing the admin bearer token on `/admin` or the `/api/admin/*`, `/api/mode`, `/api/estop` and other
  operator routes.
- Reading or changing another customer's order without its access code.
- Path traversal, injection or remote code execution through the web API, configuration upload or
  AisleBuilder.
- Leaking the admin token (for example in logs or responses).

Bugs in robot behaviour inside the simulator (collisions, failed picks) are ordinary bugs; please open a
normal issue for those.

## Reporting a vulnerability

Please report privately through GitHub's
[security advisories](https://github.com/saisasi2004/openaisle/security/advisories/new). Don't open a
public issue for a vulnerability.

Include the affected route or component, steps to reproduce, and the impact you expect. You should get
an acknowledgement within 7 days. Once a fix is ready we'll credit you in the release notes unless you
ask us not to.

## Deployment notes

- The web server binds to `127.0.0.1` by default (`web.host` in `config/openaisle.yaml`). Exposing it
  to a network is at your own risk; put it behind TLS and authentication if you do.
- The admin token comes from the environment variable named by `web.admin_token_env`
  (`OPENAISLE_ADMIN_TOKEN` by default) or is generated once in `~/.config/openaisle/admin_token`
  (mode 0600). Treat it like a password and rotate it by deleting that file.
- Run directories (`generated/`) hold the store database and a copy of the token; they are ignored by
  git and should not be published.
