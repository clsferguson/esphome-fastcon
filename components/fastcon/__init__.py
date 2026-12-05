import os
import re
import subprocess
from pathlib import Path

import esphome.codegen as cg

from .fastcon_controller import (
    AUTO_LOAD, CONFIG_SCHEMA, DEPENDENCIES, FINAL_VALIDATE_SCHEMA, FastconController, to_code as controller_to_code,
)


def component_revision():
    """Identify this component checkout, never the caller's working directory."""
    try:
        env = {key: value for key, value in os.environ.items() if key not in {
            "GIT_DIR", "GIT_WORK_TREE", "GIT_INDEX_FILE", "GIT_OBJECT_DIRECTORY",
            "GIT_ALTERNATE_OBJECT_DIRECTORIES", "GIT_COMMON_DIR", "GIT_NAMESPACE",
        }}
        component_dir = Path(__file__).resolve().parent
        # A copied component inside an unrelated Git repository must not inherit
        # that repository's revision. Only stamp a checkout tracking this file.
        subprocess.run(
            ["git", "ls-files", "--error-unmatch", "--", "__init__.py"],
            cwd=component_dir, env=env, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL, timeout=2, check=True,
        )
        result = subprocess.run(
            ["git", "rev-parse", "--short", "HEAD"],
            cwd=component_dir, env=env,
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            text=True, timeout=2, check=True,
        )
        value = result.stdout.strip()
        return value if re.fullmatch(r"[0-9a-fA-F]{4,40}", value) else "unknown"
    except (OSError, subprocess.SubprocessError, UnicodeError):
        return "unknown"


async def to_code(config):
    await controller_to_code(config)
    var = await cg.get_variable(config["id"])
    cg.add(var.set_revision(component_revision()))

__all__ = [
    "AUTO_LOAD",
    "CONFIG_SCHEMA",
    "DEPENDENCIES",
    "FINAL_VALIDATE_SCHEMA",
    "FastconController",
    "to_code",
]
