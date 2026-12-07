#!/usr/bin/env bash
# Replace src/dharma with the stack of a Dharma release (a product made from the template).
#
#   scripts/update_stack.sh <tag> [hub-url]   e.g. scripts/update_stack.sh v0.4.0
#
# Fetches the tag from the Dharma hub (default: https://github.com/DarmawanRobotics/Dharma.git)
# and stages its src/dharma in place of this one. Review with git diff --staged, then commit.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

TAG="${1:?usage: scripts/update_stack.sh <tag> [hub-url]}"
URL="${2:-https://github.com/DarmawanRobotics/Dharma.git}"
if [[ -n "$(git status --porcelain -- src/dharma)" ]]; then
    echo "src/dharma has uncommitted changes: commit or stash them first" >&2
    exit 1
fi
git fetch -q --no-tags --depth 1 "$URL" "refs/tags/$TAG"
if ! git cat-file -e FETCH_HEAD:src/dharma 2> /dev/null; then
    echo "Dharma $TAG has no src/dharma (the stack is in the hub from v0.4.0 on)" >&2
    exit 1
fi
git rm -q -r --ignore-unmatch src/dharma
git checkout FETCH_HEAD -- src/dharma
echo "src/dharma is now Dharma $TAG (staged): git diff --staged --stat, then commit"
