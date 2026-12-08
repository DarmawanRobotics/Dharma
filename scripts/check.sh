#!/usr/bin/env bash
# Local checks before a push: the checks of CI on what changed against a base ref.
#
#   scripts/check.sh [--all] [--base REF] [--distro foxy|humble|jazzy] [--domain-id N] [--no-build]
#
#   1. pre-commit on the changed files (--all: every file), the lint job of CI
#   2. when scripts/ or robots/ changed (--all: always): shell syntax and scripts/test, the
#      scripts job of CI (here when python3 has pytest, pyyaml and numpy, else in the container)
#   3. in the dev container (scripts/dev.sh): colcon build of the changed packages, their
#      dependents and what those need, then colcon test + test-result of the changed packages
#      and their dependents (--all: every package), the build-test job of CI on one distro
#
#   --base REF      compare with REF (default main): the commits since the merge base, the
#                   uncommitted changes and the untracked files
#   --all           every file and every package
#   --distro D      the dev container to use (default DHARMA_DISTRO, else humble)
#   --domain-id N   ROS_DOMAIN_ID of the build and the tests (default: ROS_DOMAIN_ID when set)
#   --no-build      no step 3 (no container needed unless step 2 falls back to it)
#
# Exit 1 when a step fails; every step runs. Start the container first: scripts/dev.sh up.
# Runs on the bash 3.2 of macOS: no mapfile, no empty "${array[@]}" under set -u.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

usage() {
    sed -n '2,/^set -/p' "$0" | sed -e '$d' -e 's/^# \{0,1\}//'
}

BASE=main
ALL=0
BUILD=1
DISTRO="${DHARMA_DISTRO:-humble}"
while [[ $# -gt 0 ]]; do
    case "$1" in
        --base) BASE="${2:-}"; shift 2 || { usage; exit 1; } ;;
        --base=*) BASE="${1#*=}"; shift ;;
        --all) ALL=1; shift ;;
        --distro) DISTRO="${2:-}"; shift 2 || { usage; exit 1; } ;;
        --distro=*) DISTRO="${1#*=}"; shift ;;
        --domain-id) export ROS_DOMAIN_ID="${2:-}"; shift 2 || { usage; exit 1; } ;;
        --domain-id=*) export ROS_DOMAIN_ID="${1#*=}"; shift ;;
        --no-build) BUILD=0; shift ;;
        -h | --help) usage; exit 0 ;;
        *) echo "unknown argument '$1'" >&2; usage; exit 1 ;;
    esac
done

FAILED=()
step() { printf '\n=== %s\n' "$*"; }
fail() { FAILED+=("$1"); echo "FAILED: $1" >&2; }
dev() { scripts/dev.sh --distro "$DISTRO" "$@"; }

# The changed paths, one per line: since the merge base with BASE, uncommitted and untracked.
# --existing leaves out the deleted ones (what pre-commit can read).
changed() {
    local filter=() base
    [[ "${1:-}" != --existing ]] || filter=(--diff-filter=d)
    base="$(git merge-base "$BASE" HEAD)"
    {
        git diff --name-only --no-renames ${filter[@]+"${filter[@]}"} "$base"
        git ls-files --others --exclude-standard
    } | sort -u
}

if [[ "$ALL" == 0 ]] && ! git rev-parse -q --verify "$BASE^{commit}" > /dev/null; then
    echo "unknown base ref '$BASE' (--base REF)" >&2
    exit 1
fi

# 1. lint
FILES=()
if [[ "$ALL" == 0 ]]; then
    while IFS= read -r file; do FILES+=("$file"); done < <(changed --existing)
fi
PRE_COMMIT=()
if command -v pre-commit > /dev/null; then
    PRE_COMMIT=(pre-commit)
elif command -v uvx > /dev/null; then
    PRE_COMMIT=(uvx pre-commit)
fi
if [[ "$ALL" == 1 ]]; then
    step "pre-commit on every file"
    ARGS=(--all-files)
else
    step "pre-commit on ${#FILES[@]} changed file(s) since $BASE"
    ARGS=(--files ${FILES[@]+"${FILES[@]}"})
fi
if [[ ${#PRE_COMMIT[@]} -eq 0 ]]; then
    fail "pre-commit: not installed (pip install pre-commit)"
elif [[ "$ALL" == 0 && ${#FILES[@]} -eq 0 ]]; then
    echo "nothing changed"
else
    "${PRE_COMMIT[@]}" run "${ARGS[@]}" || fail "pre-commit"
fi

# 2. scripts
if [[ -d scripts/test ]] && { [[ "$ALL" == 1 ]] || changed | grep -E '^(scripts|robots)/' > /dev/null; }; then
    step "scripts: shell syntax and scripts/test"
    for file in scripts/*.sh docker/entrypoint.sh; do
        [[ ! -f "$file" ]] || bash -n "$file" || fail "bash -n $file"
    done
    PYTEST=(python3 -m pytest -q -p no:cacheprovider scripts/test)
    if python3 -c 'import pytest, yaml, numpy' 2> /dev/null; then
        "${PYTEST[@]}" || fail "scripts/test"
    else
        echo "(python3 here lacks pytest, pyyaml or numpy: in the $DISTRO container)"
        dev exec "${PYTEST[@]}" || fail "scripts/test"
    fi
fi

# 3. packages
if [[ "$BUILD" == 1 ]]; then
    PACKAGES=()
    if [[ "$ALL" == 0 ]]; then
        while IFS= read -r pkg; do PACKAGES+=("$pkg"); done \
            < <(changed | python3 scripts/changed_packages.py)
    fi
    if [[ "$ALL" == 1 ]]; then
        step "colcon build and test of every package ($DISTRO, ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-default})"
        dev build || fail "colcon build"
        dev test || fail "colcon test"
    elif [[ ${#PACKAGES[@]} -eq 0 ]]; then
        step "colcon: no package changed"
    else
        step "colcon build and test of ${PACKAGES[*]} and their dependents" \
            "($DISTRO, ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-default})"
        if dev build --packages-above-and-dependencies "${PACKAGES[@]}"; then
            dev test --packages-above "${PACKAGES[@]}" || fail "colcon test"
        else
            fail "colcon build"
        fi
    fi
fi

echo
if [[ ${#FAILED[@]} -gt 0 ]]; then
    printf 'check failed: %s\n' "${FAILED[@]}" >&2
    exit 1
fi
echo "check passed"
