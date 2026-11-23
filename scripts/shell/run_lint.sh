#!/usr/bin/env bash
set -euo pipefail
while IFS= read -r -d '' file; do
  bash -n "$file"
done < <(find docker scripts -name '*.sh' -print0)
"${PYTHON:-python3}" scripts/python/lint_repository.py
