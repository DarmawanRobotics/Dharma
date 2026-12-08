#!/usr/bin/env bash
# Dev container helper (Linux / macOS): one container per ROS distro, see compose.yaml.
#
#   scripts/dev.sh [--distro foxy|humble|jazzy] <command> [args]
#
#   up             build the image if needed, start the container
#   shell          interactive shell inside (ROS and the workspace sourced)
#   build [args]   colcon build inside (args go to colcon, e.g. --packages-up-to robot_bringup)
#   test [args]    colcon test + colcon test-result inside: the stack and the bringup, not the
#                  third-party code of src/external (--base-paths src tests that too)
#   exec <command> run one command inside (ROS and the workspace sourced)
#   vnc            print the VNC / noVNC addresses (opens Screen Sharing on macOS)
#   down           stop and remove the container (build/install/log volumes are kept)
#   clean          down, then delete this distro's build/install/log volumes
#   import [--update]  vcs import external.repos (the opt-in vendor packages) into src/external
#                  (--update: move existing checkouts to the listed versions too); plain git
#                  without vcstool. The stack itself is in src/dharma of this repository.
#   doctor         check Docker, compose, CPU / memory, the architecture and the import tool
#
# A linked git worktree inside the hub (e.g. .wt/<name>) runs in its own folder of the mount.
#
# Env: DHARMA_DISTRO (default distro, humble), VNC_PASSWORD (dharma), VNC=0 (no desktop),
#      ROS_DOMAIN_ID (passed to the commands run inside when set),
#      USER_UID / USER_GID (container user; default: yours on Linux, 1000 on macOS, where
#      Docker Desktop maps file ownership of the bind mount itself)
# Runs on the bash 3.2 of macOS: no empty "${array[@]}" under set -u, no bash 4 features.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

usage() {
    sed -n '2,/^set -/p' "$0" | sed -e '$d' -e 's/^# \{0,1\}//'
}

DISTRO="${DHARMA_DISTRO:-humble}"
ARGS=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --distro) DISTRO="${2:-}"; shift 2 || { usage; exit 1; } ;;
        --distro=*) DISTRO="${1#*=}"; shift ;;
        -h | --help) usage; exit 0 ;;
        *) ARGS+=("$1"); shift ;;
    esac
done
set -- "${ARGS[@]+"${ARGS[@]}"}"
case "$DISTRO" in
    foxy) VNC_PORT=5903 NOVNC_PORT=6082 ;;
    humble) VNC_PORT=5901 NOVNC_PORT=6080 ;;
    jazzy) VNC_PORT=5902 NOVNC_PORT=6081 ;;
    *) echo "unknown distro '$DISTRO': foxy, humble or jazzy" >&2; exit 1 ;;
esac
SERVICE="dev-$DISTRO"
if [[ "$(uname -s)" == Linux ]]; then
    # the bind-mounted workspace stays yours: the container user gets your uid / gid
    export USER_UID="${USER_UID:-$(id -u)}" USER_GID="${USER_GID:-$(id -g)}"
fi
compose() { docker compose --profile "$DISTRO" "$@"; }

# The folder of this checkout under the hub mount: empty for the hub, /.wt/<name> for a linked
# worktree inside it (the container mounts the hub only).
ws_subdir() {
    local common main
    common="$(git -C "$ROOT" rev-parse --git-common-dir 2> /dev/null)" || return 0
    main="$(cd "$ROOT" && cd "$(dirname "$common")" && pwd)"
    if [[ "$ROOT" == "$main"/* ]]; then
        echo "${ROOT#"$main"}"
    elif [[ "$ROOT" != "$main" ]]; then
        echo "a worktree outside the hub ($ROOT) is not in the container mount: use .wt/<name>" >&2
        return 1
    fi
}

# Run a command in the container with ROS and the workspace sourced (arguments stay quoted).
in_container() {
    local opts=() quoted sub
    sub="$(ws_subdir)" || exit 1
    [[ -t 0 && -t 1 ]] || opts=(-T)
    [[ -z "${ROS_DOMAIN_ID:-}" ]] || opts+=(-e "ROS_DOMAIN_ID=$ROS_DOMAIN_ID")
    printf -v quoted ' %q' "$@"
    compose exec ${opts[@]+"${opts[@]}"} "$SERVICE" bash -c \
        "source /opt/ros/$DISTRO/setup.bash && cd \"\$WS$sub\" \
&& { [ ! -f install/setup.bash ] || source install/setup.bash; } &&$quoted"
}

# "path url version" for every repository of a .repos file (commented entries skipped)
repos_entries() {
    awk '
        /^[[:space:]]*#/ { next }
        /^  [^ #][^:]*:[[:space:]]*$/ { path = $1; sub(/:$/, "", path); url = ""; next }
        /^    url:/ { url = $2 }
        /^    version:/ { if (path != "" && url != "") print path, url, $2; path = "" }
    ' "$1"
}

# The same import with plain git (macOS rarely has vcstool): a version is a branch, a tag or
# a commit.
git_import() {
    local file="$1" update="$2" path url version
    while read -r path url version; do
        if [[ -d "src/$path/.git" ]]; then
            if [[ "$update" == 1 ]]; then
                git -C "src/$path" fetch -q origin "$version"
                git -C "src/$path" checkout -q FETCH_HEAD
                echo "=== src/$path -> $version"
            fi
            continue
        fi
        mkdir -p "src/$(dirname "$path")"
        git clone -q --no-checkout "$url" "src/$path"
        git -C "src/$path" checkout -q "$version"
        git -C "src/$path" submodule update -q --init --recursive
        echo "=== src/$path ($version)"
    done < <(repos_entries "$file")
}

import_repos() {
    local flags=(--recursive --skip-existing) update=0 file=external.repos
    if [[ "${1:-}" == "--update" ]]; then flags=(--recursive) update=1; fi
    if command -v vcs > /dev/null; then
        vcs import "${flags[@]}" src < "$file"
    else
        git_import "$file" "$update"
    fi
}

# Is the machine ready for the dev container? Prints one line per check, exit 1 on a failure.
doctor() {
    local failed=0 cpus mem arch
    if ! docker info > /dev/null 2>&1; then
        echo "FAIL docker: not running (start Docker Desktop, OrbStack or colima)"
        return 1
    fi
    echo "ok   docker $(docker version --format '{{.Server.Version}}' 2> /dev/null)"
    if docker compose version > /dev/null 2>&1; then
        echo "ok   $(docker compose version | head -n1)"
    else
        echo "FAIL docker compose v2 missing"; failed=1
    fi
    arch="$(docker info --format '{{.Architecture}}' 2> /dev/null || echo unknown)"
    cpus="$(docker info --format '{{.NCPU}}' 2> /dev/null || echo 0)"
    mem="$(docker info --format '{{.MemTotal}}' 2> /dev/null || echo 0)"
    mem=$((mem / 1024 / 1024 / 1024))
    echo "ok   engine $arch, $cpus CPUs, ${mem} GiB (images are built natively, no emulation)"
    if [[ "$mem" -lt 8 ]]; then
        echo "WARN less than 8 GiB for Docker: raise it (Docker Desktop: Settings > Resources)"
        echo "     or build with fewer jobs: scripts/dev.sh build --parallel-workers 1"
    fi
    if command -v vcs > /dev/null; then echo "ok   vcs (vcstool)"; else echo "ok   git import (no vcstool)"; fi
    return "$failed"
}

project_name() {
    echo "${COMPOSE_PROJECT_NAME:-$(sed -n 's/^name: *//p' compose.yaml)}"
}

case "${1:-}" in
    up)
        if [[ -n "$(ws_subdir)" ]]; then
            echo "run up from the hub checkout: it mounts the hub, worktrees included" >&2
            exit 1
        fi
        compose up -d --build "$SERVICE"
        echo "$SERVICE up: VNC localhost:$VNC_PORT, noVNC http://localhost:$NOVNC_PORT/vnc.html"
        echo "password: ${VNC_PASSWORD:-dharma}"
        ;;
    shell) compose exec "$SERVICE" bash ;;
    build) shift; in_container colcon build "$@" ;;
    exec)
        shift
        [[ $# -gt 0 ]] || { usage; exit 1; }
        in_container "$@"
        ;;
    test)
        shift
        paths=(--base-paths)
        for dir in src/*/; do
            [[ "$dir" == src/external/ ]] || paths+=("${dir%/}")
        done
        case " $* " in *" --base-paths "*) paths=() ;; esac
        in_container colcon test-result --delete-yes # the result is that of this run only
        in_container colcon test ${paths[@]+"${paths[@]}"} "$@"
        in_container colcon test-result --verbose
        ;;
    vnc)
        echo "VNC   vnc://localhost:$VNC_PORT  (password: ${VNC_PASSWORD:-dharma})"
        echo "noVNC http://localhost:$NOVNC_PORT/vnc.html?resize=remote&autoconnect=true"
        if [[ "$(uname -s)" == Darwin ]]; then open "vnc://localhost:$VNC_PORT"; fi
        ;;
    down) compose stop "$SERVICE" && compose rm -f "$SERVICE" ;;
    clean)
        compose stop "$SERVICE" && compose rm -f "$SERVICE"
        project="$(project_name)"
        for volume in build install log; do
            docker volume rm "${project}_${volume}-$DISTRO" 2> /dev/null || true
        done
        echo "removed the $DISTRO build/install/log volumes"
        ;;
    import) shift; import_repos "$@" ;;
    doctor) doctor ;;
    *) usage; exit 1 ;;
esac
