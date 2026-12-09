#!/usr/bin/env bash
# Check or install what the stack needs on a robot computer, a dev machine or in the dev image.
# The workspace bootstrap (external, fast_lio, rosdep, build) lives here; the components of the
# computer (ros, tools, livox, service, timesync, ptp) come from scripts/provision.sh.
#
# A robot runs the stack as released: its Dharma workspace is a clone of the hub at a release
# tag, built here; the vendor's packages build in a workspace of their own, and the robot config
# folder (robots/example; scripts/new_robot.py) lives in the robot config repository:
#   git clone --branch v0.4.0 https://github.com/DarmawanRobotics/Dharma.git ~/dharma
#   ~/dharma/scripts/setup.sh install
#   DHARMA_ROBOT_CONFIG=~/dharma_robots/m20 VENDOR_SETUP=~/vendor_ws/install/setup.bash \
#       ~/dharma/scripts/setup.sh install service   # both land in /etc/dharma/robot.env
#
#   scripts/setup.sh                       # same as: check
#   scripts/setup.sh check [component ...] # status of every (or these) component(s)
#   scripts/setup.sh install               # install the default components that are missing
#   scripts/setup.sh install livox external build # only these (a Livox LiDAR, FAST-LIO)
#   scripts/setup.sh install fast_lio build # FAST-LIO alone: a LiDAR that is not a Livox
#   scripts/setup.sh install all           # every component, service included
#
# Components: ros tools livox external fast_lio rosdep build service timesync ptp (the stack is
# in src/dharma of this repository)
#   external the vendor packages of external.repos (livox_ros_driver2, FAST_LIO) under src/;
#            not in the default install: livox_ros_driver2 needs the livox component first
#   fast_lio FAST_LIO of external.repos alone, for a LiDAR that is not a Livox (RoboSense,
#            Velodyne, Ouster): it builds without livox_ros_driver2, so it needs neither the
#            driver nor Livox-SDK2; not in the default install
#   rosdep   the system dependencies of every package under src/; the packages of external.repos
#            themselves are skipped (built from src/, or opt-in while not checked out)
#   build    colcon build of the workspace; the stamp holds the commit of every checkout, so
#            check asks for a rebuild after the hub or any repository moved
#   the others: see scripts/provision.sh
# Env: BUILD_WORKERS / BUILD_JOBS (lower them when the build runs out of memory), and those of
#      scripts/provision.sh
set -euo pipefail

# shellcheck source=scripts/provision.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/provision.sh"

BUILD_WORKERS="${BUILD_WORKERS:-}"
BUILD_JOBS="${BUILD_JOBS:-}"
BUILD_STAMP="$ROOT/install/.build_commit"

ALL=(ros tools livox external fast_lio rosdep build service timesync ptp)
DEFAULT_INSTALL=(tools rosdep build)
SCRIPT=setup.sh

repo_paths() { # the checkout paths of a .repos file
    sed -nE 's/^  ([A-Za-z0-9_./-]+):[[:space:]]*$/\1/p' "$1"
}
repos_subset() { # repos_subset <file> <checkout ...>: a .repos file of these checkouts only
    local file=$1
    shift
    awk -v keep=" $* " '
        /^[^ #]/ { print; next }
        /^  [^ #]/ { name = $1; sub(/:$/, "", name); on = index(keep, " " name " ") > 0 }
        on && /^  / && !/^ *#/ { print }
    ' "$file"
}
checked_out() { # every checkout of a .repos file under src/, else the missing ones
    local missing=() checkout
    for checkout in $(repo_paths "$1"); do
        [[ -d "$ROOT/src/$checkout/.git" ]] || missing+=("$checkout")
    done
    [[ ${#missing[@]} -eq 0 ]] && echo "src/: every repository of $(basename "$1")" && return 0
    echo "not checked out: ${missing[*]}"
    return 1
}
check_external() {
    checked_out "$ROOT/external.repos"
}
install_external() {
    command -v vcs > /dev/null || apt_install python3-vcstool
    vcs import --recursive --skip-existing "$ROOT/src" < "$ROOT/external.repos"
}

# FAST_LIO alone (a LiDAR that is not a Livox): without livox_ros_driver2 it builds without the
# Livox input, so neither the driver nor Livox-SDK2 is needed.
FAST_LIO_CHECKOUT=external/FAST_LIO
check_fast_lio() {
    [[ -d "$ROOT/src/$FAST_LIO_CHECKOUT/.git" ]] && echo "src/$FAST_LIO_CHECKOUT" && return 0
    echo "not checked out: $FAST_LIO_CHECKOUT"
    return 1
}
install_fast_lio() {
    command -v vcs > /dev/null || apt_install python3-vcstool
    repos_subset "$ROOT/external.repos" "$FAST_LIO_CHECKOUT" \
        | vcs import --recursive --skip-existing "$ROOT/src"
}

# The keys of the packages of external.repos, always skipped (as CI and the dev image do): no ROS
# distribution releases them, rosdep finds a checked-out one under src/ (--ignore-src), and one
# that is not checked out is opt-in: FAST_LIO alone still declares livox_ros_driver2.
EXTERNAL_KEYS="livox_ros_driver2 fast_lio"

check_rosdep() {
    check_ros > /dev/null || { echo "needs ROS"; return 1; }
    [[ -d /etc/ros/rosdep/sources.list.d ]] || { echo "rosdep not initialised"; return 1; }
    source_ros
    local report=/tmp/dharma_rosdep.log
    rosdep check --from-paths "$ROOT/src" --ignore-src --rosdistro "$ROS_DISTRO" \
        --skip-keys "$EXTERNAL_KEYS" > "$report" 2>&1 \
        && echo "all system dependencies installed" && return 0
    echo "missing keys, see $report"
    return 1
}
install_rosdep() {
    [[ -d /etc/ros/rosdep/sources.list.d ]] || $SUDO rosdep init
    source_ros
    rosdep update --rosdistro "$ROS_DISTRO" --include-eol-distros # foxy is end of life
    rosdep install --from-paths "$ROOT/src" --ignore-src -r -y --rosdistro "$ROS_DISTRO" \
        --skip-keys "$EXTERNAL_KEYS"
}

# The commit of the hub (the stack included) and of every checkout of external.repos, one per line.
checkout_commits() {
    local checkout
    echo "hub $(git -C "$ROOT" rev-parse HEAD 2> /dev/null || echo none)"
    for checkout in $(repo_paths "$ROOT/external.repos"); do
        if [[ -d "$ROOT/src/$checkout/.git" ]]; then
            echo "src/$checkout $(git -C "$ROOT/src/$checkout" rev-parse HEAD 2> /dev/null || echo none)"
        else
            echo "src/$checkout none"
        fi
    done
}
check_build() {
    [[ -f "$ROOT/install/setup.bash" ]] || { echo "workspace not built"; return 1; }
    local n now built changed
    n=$(find "$ROOT/install" -mindepth 1 -maxdepth 1 -type d | wc -l)
    now=$(checkout_commits)
    built=$(cat "$BUILD_STAMP" 2> /dev/null || true)
    if [[ "$built" != "$now" ]]; then
        changed=$(grep -vxF -f <(printf '%s\n' "$built") <<< "$now" | cut -d' ' -f1 | paste -sd' ' - || true)
        echo "changed since the build: ${changed:-the build stamp}: rebuild"
        return 1
    fi
    echo "$n packages in install/, built from the current commit of $(wc -l <<< "$now") checkouts"
}
install_build() {
    source_ros
    local args=(--cmake-args -DCMAKE_BUILD_TYPE=Release)
    [[ -n "$BUILD_WORKERS" ]] && args=(--parallel-workers "$BUILD_WORKERS" "${args[@]}")
    [[ -n "$BUILD_JOBS" ]] && export MAKEFLAGS="-j$BUILD_JOBS"
    (cd "$ROOT" && colcon build "${args[@]}")
    checkout_commits > "$BUILD_STAMP"
}

main "$@"
