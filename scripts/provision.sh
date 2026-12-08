#!/usr/bin/env bash
# Check or provision this computer for the stack: ROS, tools, the Livox SDK, the boot service and
# time synchronisation. Nothing here reads the workspace's checkouts, so a Docker layer that runs
# it is not rebuilt when the workspace bootstrap (scripts/setup.sh) changes.
#
#   scripts/provision.sh                       # same as: check
#   scripts/provision.sh check [component ...] # status of every (or these) component(s)
#   scripts/provision.sh install               # install the default components that are missing
#   scripts/provision.sh install livox         # only these (Livox-SDK2: a Livox LiDAR only)
#   scripts/provision.sh install all           # every component, service included
#
# Components: ros tools livox service timesync ptp
#   ros      ROS 2 $ROS_DISTRO from packages.ros.org (ros-base)
#   tools    colcon, rosdep, vcstool, git, cmake, tmux, the Python packages of the stack
#   livox    Livox-SDK2 (for livox_ros_driver2); not in the default install: a Livox LiDAR only
#   service  a systemd unit running `ros2 launch dharma_bringup robot.launch.py config:=<folder>`
#            at boot, the folder from DHARMA_ROBOT_CONFIG of /etc/$SERVICE_NAME/robot.env; it
#            disables an old robot_bringup.service and starts its file from that service's
#   timesync chrony: the system clock follows TIME_SERVERS and serves the robot's computers in
#            TIME_ALLOW (scripts/timesync.sh)
#   ptp      the LiDAR (LIDAR_IP or PTP_IFACE) stamps with this computer's clock over PTP
# Env: ROS_DISTRO (the one in /opt/ros, else the one of the Ubuntu release: 20.04 foxy,
#      22.04 humble, 24.04 jazzy), ROS_SETUP (/opt/ros/$ROS_DISTRO/setup.bash, the file
#      sourced before rosdep and colcon), LIVOX_SDK_REF (a pinned commit), SERVICE_NAME (dharma),
#      FORCE=1 (reinstall anyway), TIME_SERVERS, TIME_ALLOW, LIDAR_IP, PTP_IFACE,
#      PTP_TIMESTAMPING (see scripts/timesync.sh), DHARMA_ROBOT_CONFIG / VENDOR_SETUP (written
#      into a new /etc/$SERVICE_NAME/robot.env by install service)
# scripts/setup.sh sources this file for its components and helpers.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# The ROS 2 distro of this computer: the installed one, else the one of the Ubuntu release.
default_distro() {
    local installed codename
    installed=$(find /opt/ros -mindepth 1 -maxdepth 1 -type d -printf '%f\n' 2> /dev/null | sort | tail -n1)
    [[ -n "$installed" ]] && echo "$installed" && return 0
    codename=$(. /etc/os-release 2> /dev/null && echo "${VERSION_CODENAME:-}")
    case "$codename" in
        focal) echo foxy ;;
        noble) echo jazzy ;;
        *) echo humble ;;
    esac
}
ROS_DISTRO="${ROS_DISTRO:-$(default_distro)}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/$ROS_DISTRO/setup.bash}"
LIVOX_SDK_REPO="${LIVOX_SDK_REPO:-https://github.com/Livox-SDK/Livox-SDK2.git}"
LIVOX_SDK_REF="${LIVOX_SDK_REF:-c0796f04c143143899c87a773d9f6b7136453c0b}" # master, 2026-12-07
SERVICE_NAME="${SERVICE_NAME:-dharma}"
SERVICE_ETC="${SERVICE_ROOT:-}/etc" # SERVICE_ROOT: write into a test directory
SERVICE_FILE="$SERVICE_ETC/systemd/system/$SERVICE_NAME.service"
ENV_FILE="$SERVICE_ETC/$SERVICE_NAME/robot.env"
# The service of the template's robot_bringup package before 0.5: replaced by this one.
LEGACY_SERVICE=robot_bringup
LEGACY_SERVICE_FILE="$SERVICE_ETC/systemd/system/$LEGACY_SERVICE.service"
LEGACY_ENV_FILE="$SERVICE_ETC/$LEGACY_SERVICE/robot.env"

ALL=(ros tools livox service timesync ptp)
DEFAULT_INSTALL=(tools)
SCRIPT=provision.sh

SUDO=$([[ "$(id -u)" -eq 0 ]] && echo "" || echo "sudo")
IN_DOCKER=$([[ -f /.dockerenv ]] && echo 1 || echo 0)
if [[ -t 1 ]]; then
    GREEN=$'\e[32m' RED=$'\e[31m' YELLOW=$'\e[33m' BOLD=$'\e[1m' RESET=$'\e[0m'
else
    GREEN="" RED="" YELLOW="" BOLD="" RESET=""
fi

log() { echo "${BOLD}==>${RESET} $*"; }
usage() { sed -n '2,/^set -/p' "$0" | sed -e '$d' -e 's/^# \{0,1\}//'; }
apt_install() {
    $SUDO apt-get update -qq || log "${YELLOW}apt-get update had errors (check the mirrors)${RESET}"
    $SUDO apt-get -o DPkg::Lock::Timeout=180 install -y --no-install-recommends "$@"
}
source_ros() {
    set +u
    # shellcheck disable=SC1090
    source "$ROS_SETUP"
    set -u
}

# ---------------------------------------------------------------- components
# Each component has check_<name> (exit 0 = ok, prints one detail line) and install_<name>.

check_ros() {
    [[ -f "/opt/ros/$ROS_DISTRO/setup.bash" ]] && echo "/opt/ros/$ROS_DISTRO" && return 0
    echo "ROS 2 $ROS_DISTRO not found"
    return 1
}
install_ros() {
    apt_install software-properties-common curl gnupg lsb-release locales
    $SUDO add-apt-repository -y universe
    $SUDO curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main" \
        | $SUDO tee /etc/apt/sources.list.d/ros2.list > /dev/null
    apt_install "ros-$ROS_DISTRO-ros-base"
}

TOOLS=(colcon rosdep vcs git cmake g++ tmux curl)
check_tools() {
    local missing=() cmd
    for cmd in "${TOOLS[@]}"; do
        command -v "$cmd" > /dev/null || missing+=("$cmd")
    done
    python3 -c 'import loguru, scipy, yaml' 2> /dev/null || missing+=("python3-loguru/scipy/yaml")
    [[ ${#missing[@]} -eq 0 ]] && echo "${TOOLS[*]}" && return 0
    echo "missing: ${missing[*]}"
    return 1
}
install_tools() {
    apt_install python3-colcon-common-extensions python3-rosdep python3-vcstool python3-pip \
        python3-scipy python3-yaml git cmake build-essential tmux curl ca-certificates
    # loguru: an optional import of dharma_utils that no package.xml declares, so rosdep never
    # installs it. Ubuntu 20.04 (foxy) has no python3-loguru package.
    if ! apt_install python3-loguru; then
        log "${YELLOW}no python3-loguru package: installing loguru with pip${RESET}"
        $SUDO pip3 install loguru
    fi
}

check_livox() {
    [[ -f /usr/local/lib/liblivox_lidar_sdk_shared.so ]] \
        && echo "/usr/local/lib/liblivox_lidar_sdk_shared.so" && return 0
    echo "Livox-SDK2 not installed"
    return 1
}
install_livox() {
    local tmp
    tmp=$(mktemp -d)
    # a commit, a tag or a branch
    git -C "$tmp" init -q
    git -C "$tmp" fetch -q --depth 1 "$LIVOX_SDK_REPO" "$LIVOX_SDK_REF"
    git -C "$tmp" checkout -q FETCH_HEAD
    # GCC 13 (Ubuntu 24.04) no longer includes <cstdint> transitively; the SDK relies on it
    cmake -S "$tmp" -B "$tmp/build" -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_CXX_FLAGS="-include cstdint"
    cmake --build "$tmp/build" -j"$(nproc)"
    $SUDO cmake --install "$tmp/build"
    $SUDO ldconfig
    rm -rf "$tmp"
}

# DHARMA_ROBOT_CONFIG: the robot config folder the service launches (robot.yaml, bringup.yaml,
# stack.yaml, sim.yaml, sites/; scripts/new_robot.py writes one). VENDOR_SETUP: the setup.bash of
# the workspace with the vendor's packages, sourced before the stack, so the stack's packages win
# (empty: none). Both are written, as absolute paths, into a new environment file when set at
# install (DHARMA_ROBOT_CONFIG=... install service). A new file takes the values of the old
# service's file (LEGACY_ENV_FILE) when there is one.
# A set variable wins over the launch default of its argument (robot_ns, robot_driver, odometry,
# site, sites_dir). The namespace, the odometry and the sites directory are left to the launch
# (the folder's robot.yaml, bringup.yaml and sites/, then dharma_bringup), so the file only
# shows them.
LAUNCH_DEFAULTS=(ROBOT_NS ODOMETRY SITES_DIR)
# An absolute path (~ expanded, relative to the current folder); empty stays empty.
abs_path() { # abs_path <path>
    local path="${1/#\~/$HOME}"
    [[ -n "$path" ]] || return 0
    [[ "$path" == /* ]] || path="$PWD/$path"
    realpath -m -- "$path" 2> /dev/null || echo "$path"
}
env_template() { # env_template [old environment file whose values it keeps]
    local old="${1:-}" line name names=() value
    while IFS= read -r line; do
        name="${line%%=*}"
        if [[ "$line" != \#* && "$line" == *=* ]]; then
            names+=("$name")
            # the old value, but the distro of this computer and a path given at install win
            if [[ -n "$old" && "$name" != ROS_DISTRO ]] \
                && [[ "$line" == *= || ( "$name" != DHARMA_ROBOT_CONFIG && "$name" != VENDOR_SETUP ) ]] \
                && grep -Eq "^[[:space:]]*(export[[:space:]]+)?$name=" "$old"; then
                value=$(env_value "$old" "$name")
                line="$name=$value"
            fi
        fi
        echo "$line"
    done < <(printf '%s\n' \
        "# $SERVICE_NAME.service environment (also read by bash): no comments after values" \
        "ROS_DISTRO=$ROS_DISTRO" 'ROS_DOMAIN_ID=0' 'RMW_IMPLEMENTATION=rmw_fastrtps_cpp' \
        "DHARMA_ROBOT_CONFIG=$(abs_path "${DHARMA_ROBOT_CONFIG:-}")" \
        "VENDOR_SETUP=$(abs_path "${VENDOR_SETUP:-}")" \
        'ROBOT_DRIVER=' 'SITE=' \
        '# Unset: the launch default (the folder). Set one only on purpose, e.g.' \
        '# ROBOT_NS=robot' '# ODOMETRY=fast_lio' '# SITES_DIR=~/dharma/map' \
        'OPENBLAS_NUM_THREADS=1' 'OMP_NUM_THREADS=1')
    [[ -n "$old" ]] || return 0
    # what else the old file sets (e.g. ROBOT_NS on purpose), as it was
    echo "# from $old"
    while IFS= read -r line; do
        name="${line#export }"
        name="${name%%=*}"
        [[ " ${names[*]} " == *" $name "* ]] || echo "$line"
    done < <(grep -E '^[[:space:]]*(export[[:space:]]+)?[A-Za-z_][A-Za-z0-9_]*=' "$old" | sed -E 's/^[[:space:]]+//')
}
# The variables of LAUNCH_DEFAULTS that an environment file sets (a non-empty value).
env_launch_defaults() { # env_launch_defaults <file>
    local name
    [[ -f "$1" ]] || return 0
    for name in "${LAUNCH_DEFAULTS[@]}"; do
        grep -Eq "^[[:space:]]*(export[[:space:]]+)?$name=[^[:space:]]" "$1" && echo "$name"
    done
    return 0
}
# The value of one variable of an environment file (the last line that sets it; empty: unset).
env_value() { # env_value <file> <name>
    [[ -f "$1" ]] || return 0
    sed -nE "s/^[[:space:]]*(export[[:space:]]+)?$2=[\"']?([^\"']*)[\"']?[[:space:]]*$/\\2/p" "$1" | tail -n1
}
# Why the robot config folder or the vendor setup of an environment file cannot be launched;
# nothing when they can.
config_problem() { # config_problem <env file>
    local folder vendor
    vendor=$(env_value "$1" VENDOR_SETUP)
    if [[ -n "$vendor" && ( "$vendor" != /* || ! -f "$vendor" ) ]]; then
        echo "VENDOR_SETUP=$vendor in $1: empty or the absolute path of a setup.bash"
        return 0
    fi
    folder=$(env_value "$1" DHARMA_ROBOT_CONFIG) # systemd expands no ~: an absolute path
    if [[ -z "$folder" ]]; then
        echo "set DHARMA_ROBOT_CONFIG in $1 (the robot config folder)"
    elif [[ "$folder" != /* ]]; then
        echo "DHARMA_ROBOT_CONFIG=$folder in $1: an absolute path (systemd expands no ~)"
    elif [[ ! -f "$folder/robot.yaml" ]]; then
        echo "DHARMA_ROBOT_CONFIG=$folder: no robot.yaml (scripts/new_robot.py writes a folder)"
    fi
}
service_unit() {
    cat << EOF
[Unit]
Description=Dharma robot stack (dharma_bringup robot.launch.py)
After=network-online.target
Wants=network-online.target
StartLimitIntervalSec=0

[Service]
Type=simple
User=$(id -un)
WorkingDirectory=$ROOT
EnvironmentFile=-$ENV_FILE
Environment=PYTHONUNBUFFERED=1
Environment=RCUTILS_COLORIZED_OUTPUT=0
ExecStart=/bin/bash -c 'source /opt/ros/$ROS_DISTRO/setup.bash && { [ -z "\$\${VENDOR_SETUP:-}" ] || source "\$\$VENDOR_SETUP"; } && source $ROOT/install/setup.bash && exec ros2 launch dharma_bringup robot.launch.py config:="\$\$DHARMA_ROBOT_CONFIG"'
Restart=always
RestartSec=5
# SIGINT to ros2 launch only: it stops every node once; leftovers get SIGKILL after the timeout
KillSignal=SIGINT
KillMode=mixed
TimeoutStopSec=30

[Install]
WantedBy=multi-user.target
EOF
}
check_service() {
    [[ "$IN_DOCKER" == "1" ]] && echo "skipped in docker" && return 0
    [[ -f "$SERVICE_FILE" ]] || { echo "$SERVICE_NAME.service not installed"; return 1; }
    service_unit | cmp -s - "$SERVICE_FILE" \
        || { echo "$SERVICE_FILE is outdated (other path or user)"; return 1; }
    systemctl is-enabled "$SERVICE_NAME.service" > /dev/null 2>&1 \
        || { echo "$SERVICE_NAME.service installed but not enabled at boot"; return 1; }
    local set_here note="" problem
    problem=$(config_problem "$ENV_FILE")
    [[ -z "$problem" ]] || { echo "$problem"; return 1; }
    set_here=$(env_launch_defaults "$ENV_FILE" | xargs)
    # A file from before the launch defaults (e.g. SITES_DIR=$HOME/sites): kept, but named.
    [[ -n "$set_here" ]] && note="; ${YELLOW}warning${RESET}: $ENV_FILE sets $set_here over the launch default (delete the line unless on purpose)"
    echo "$SERVICE_NAME.service enabled ($(systemctl is-active "$SERVICE_NAME.service"))$note"
}
install_service() {
    local old=""
    if [[ "$SERVICE_NAME" != "$LEGACY_SERVICE" && -f "$LEGACY_SERVICE_FILE" ]]; then
        $SUDO systemctl disable --now "$LEGACY_SERVICE.service" || true
        log "disabled $LEGACY_SERVICE.service (replaced by $SERVICE_NAME.service; delete $LEGACY_SERVICE_FILE when done)"
    fi
    if [[ ! -f "$ENV_FILE" ]]; then
        [[ "$SERVICE_NAME" == "$LEGACY_SERVICE" || ! -f "$LEGACY_ENV_FILE" ]] || old="$LEGACY_ENV_FILE"
        env_template "$old" | $SUDO install -D -m 640 -g "$(id -gn)" /dev/stdin "$ENV_FILE"
        log "created $ENV_FILE${old:+ from $old}: set DHARMA_ROBOT_CONFIG (the robot config folder), ROBOT_DRIVER and SITE"
    fi
    service_unit | $SUDO tee "$SERVICE_FILE" > /dev/null
    $SUDO systemctl daemon-reload
    $SUDO systemctl enable "$SERVICE_NAME.service"
    log "start: sudo systemctl restart $SERVICE_NAME   logs: journalctl -fu $SERVICE_NAME"
}

# One clock for every stamp: the system clock (chrony) and the LiDAR's (PTP), see timesync.sh.
timesync_check() { # timesync_check <part>
    local out
    out=$("$ROOT/scripts/timesync.sh" check "$1") || { echo "${out#*: }"; return 1; }
    echo "${out#*: }"
}
check_timesync() { timesync_check chrony; }
install_timesync() { "$ROOT/scripts/timesync.sh" install chrony; }
check_ptp() { timesync_check ptp; }
install_ptp() { "$ROOT/scripts/timesync.sh" install ptp; }

# ---------------------------------------------------------------- driver

check_one() {
    local name=$1 detail status
    if detail=$("check_$name" 2>&1); then
        status="${GREEN}ok     ${RESET}"
    else
        status="${RED}missing${RESET}"
    fi
    printf '  %-10s %s  %s\n' "$name" "$status" "$(echo "$detail" | tail -n1)"
    [[ "$status" == *ok* ]]
}

do_check() { # do_check [component ...]   (default: every component)
    local failed=0 name targets=("$@")
    [[ ${#targets[@]} -eq 0 ]] && targets=("${ALL[@]}")
    echo "${BOLD}$SCRIPT ($([[ $IN_DOCKER == 1 ]] && echo docker || echo host), $(uname -m), ROS $ROS_DISTRO)${RESET}"
    for name in "${targets[@]}"; do
        declare -F "check_$name" > /dev/null || { echo "${RED}unknown component: $name${RESET}"; exit 1; }
        check_one "$name" || failed=$((failed + 1))
    done
    if [[ $failed -eq 0 ]]; then
        echo "${GREEN}everything is ready${RESET}"
    else
        echo "${YELLOW}$failed component(s) need attention: scripts/$SCRIPT install <component>${RESET}"
    fi
}

do_install() {
    local targets=("$@") name
    [[ ${#targets[@]} -eq 0 ]] && targets=("${DEFAULT_INSTALL[@]}")
    [[ "${targets[0]}" == "all" ]] && targets=("${ALL[@]}")
    for name in "${targets[@]}"; do
        declare -F "install_$name" > /dev/null || { echo "${RED}unknown component: $name${RESET}"; exit 1; }
        if [[ "${FORCE:-0}" != "1" ]] && "check_$name" > /dev/null 2>&1; then
            echo "  $name: already ok"
            continue
        fi
        log "installing $name"
        "install_$name"
        check_one "$name" || { echo "${RED}$name still not ok after install${RESET}"; exit 1; }
    done
}

main() {
    case "${1:-check}" in
        check) shift || true; do_check "$@" ;;
        install) shift; do_install "$@" ;;
        -h | --help) usage ;;
        *) usage; exit 1 ;;
    esac
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    main "$@"
fi
