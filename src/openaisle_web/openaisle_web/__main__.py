"""Start the web backend: ``python -m openaisle_web --run generated/small``."""

from __future__ import annotations

import argparse
import logging
import os
from pathlib import Path
import sys

import yaml


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m openaisle_web")
    parser.add_argument("--run", type=Path, required=True, help="generated run directory with openaisle.sqlite3")
    parser.add_argument("--config", type=Path, default=Path("config/openaisle.yaml"),
                        help="canonical configuration edited by the AisleBuilder page")
    parser.add_argument("--host")
    parser.add_argument("--port", type=int)
    args = parser.parse_args(argv)

    import uvicorn  # noqa: PLC0415

    from .app import create_app, load_token  # noqa: PLC0415

    resolved = yaml.safe_load((args.run / "resolved.yaml").read_text(encoding="utf-8"))
    web = resolved["web"]
    if not web["enabled"]:
        print("openaisle-web: web.enabled is false in this run's configuration", file=sys.stderr)
        return 2
    config_home = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
    token, source = load_token(args.run, web["admin_token_env"], os.environ,
                               user_file=config_home / "openaisle" / "admin_token")
    try:
        app = create_app(args.run, args.config, admin_token=token)
    except FileNotFoundError as error:
        print(f"openaisle-web: {error}", file=sys.stderr)
        return 2
    host, port = args.host or web["host"], args.port or web["port"]
    print(f"OpenAisle web on http://{host}:{port}/ (storefront) and http://{host}:{port}/admin "
          f"(admin token from {source})", flush=True)
    # Camera frames are polled several times a second per feed; keep them out of the access log.
    logging.getLogger("uvicorn.access").addFilter(
        lambda record: "/api/admin/cameras/" not in record.getMessage())
    uvicorn.run(app, host=host, port=port, log_level="info")
    return 0


if __name__ == "__main__":
    sys.exit(main())
