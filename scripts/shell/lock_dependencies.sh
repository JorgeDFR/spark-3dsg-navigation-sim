#!/usr/bin/env bash
set -euo pipefail
manifest="${1:?provide a maintainer manifest}"
destination="${2:?provide an output directory}"
scratch=$(mktemp -d)
trap 'rm -rf "$scratch"' EXIT
vcs import "$scratch" --workers 1 < "$manifest"
candidate=$(mktemp -p "$destination" --suffix=.repos candidate.XXXXXX)
vcs export --exact "$scratch" > "$candidate"
printf 'Resolved candidate to %s. Review and smoke-build before promoting revisions.\n' "$candidate"
