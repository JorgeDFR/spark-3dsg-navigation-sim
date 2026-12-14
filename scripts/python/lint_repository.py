import ast
import re
from pathlib import Path
from xml.etree.ElementTree import parse

import yaml

for directory in ("src", "tests", "scripts/python", "visualization"):
    for source in Path(directory).rglob("*.py"):
        ast.parse(source.read_text(encoding="utf-8"), filename=str(source))

for directory in ("config", "data/worlds", "scenarios", "examples", "tests/fixtures/worlds"):
    for source in Path(directory).rglob("*.yaml"):
        yaml.safe_load(source.read_text(encoding="utf-8"))
yaml.safe_load(Path("compose.yaml").read_text())
yaml.safe_load(Path("docker/compose.visualization.yaml").read_text())
yaml.safe_load(Path("docker/compose.chat.yaml").read_text())
parse("src/spark_navigation_sim/package.xml")
parse("visualization/spark_rviz_ready/package.xml")
parse("visualization/spark_rviz_ready/plugins.xml")

for lock in Path("dependencies/locks").glob("*.repos"):
    entries = yaml.safe_load(lock.read_text())["repositories"]
    for name, entry in entries.items():
        assert entry["type"] == "git" and entry["url"].startswith("https://"), (lock, name)
        assert re.fullmatch("[0-9a-f]{40}", entry["version"]), (lock, name)

print("Repository lint passed")
