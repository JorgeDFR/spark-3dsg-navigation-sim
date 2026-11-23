#!/usr/bin/env bash
set -euo pipefail
destination="${1:?provide an import directory}"
manifest="${2:?provide an exact-SHA lock}"
python3 - "$manifest" <<'PY'
from pathlib import Path
import re
import sys

import yaml

for name, entry in yaml.safe_load(Path(sys.argv[1]).read_text())["repositories"].items():
    if (entry["type"] != "git" or not entry["url"].startswith("https://")
            or not re.fullmatch("[0-9a-f]{40}", entry["version"])):
        sys.exit(f"{name}: expected an HTTPS Git URL and full commit SHA")
PY
mkdir -p "$destination"
vcs import "$destination" --workers 1 < "$manifest"
