"""Run the Robot Studio gateway on loopback.

Set ROBOT_STUDIO_BOOTSTRAP=module:function to a trusted Python function
returning a populated RobotStudioRegistry. Do not expose this service directly
on a public interface; only the authenticated Next.js server should proxy it.
"""
from __future__ import annotations

import importlib
import os


def main() -> None:
    bootstrap_path = os.getenv("ROBOT_STUDIO_BOOTSTRAP", "").strip()
    if ":" not in bootstrap_path:
        raise SystemExit(
            "Set ROBOT_STUDIO_BOOTSTRAP=module:function to load trusted local robot runtimes.")
    module_name, function_name = bootstrap_path.split(":", 1)
    module = importlib.import_module(module_name)
    bootstrap = getattr(module, function_name)
    registry = bootstrap()
    from .app import create_app
    import uvicorn

    application = create_app(registry)
    uvicorn.run(
        application,
        host="127.0.0.1",
        port=int(os.getenv("ROBOT_STUDIO_PORT", "8765")),
        log_level=os.getenv("ROBOT_STUDIO_LOG_LEVEL", "info"),
    )


if __name__ == "__main__":
    main()
