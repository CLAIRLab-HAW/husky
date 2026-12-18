#!/usr/bin/env bash
#
# All-in-one installer for the Clearpath a200 custom setup + OnRobot RG6.
#
# Does all of this in one go, in this order ("optional" = it asks first):
#   - clone the husky repo to ~/husky and the tools repo to ~/tools (or pull them), FIRST, because everything this
#     installer builds or deploys is resolved against that checkout; LAST, after every build, point
#     /etc/clearpath/robot.yaml at its setup/config/robot.yaml as a SYMLINK (the official Clearpath way): no network
#     dependency in the boot path, and a 'git pull' takes effect immediately (clearpath-robot-check md5sums the file
#     every second).
#   - boot service clearpath-custom-setup: patches the generated configs on
#     EVERY boot (realsense mesh uris, arm joint_states bus, rg6 srdf)
#   - udev rules (/etc/udev/rules.d/99-husky.rules), netplan (/etc/netplan/01-netcfg.yaml),
#     disable systemd-networkd (NetworkManager), WiFi power save off
#     (/etc/NetworkManager/conf.d/zz-clair-wifi-powersave-off.conf)
#   - optional: chrony against ntp.haw-hamburg.de in place of htpdate/systemd-timesyncd (R69)
#   - sysctl 10-ur-reserved-ports.conf: takes the UR driver ports 50001-50004 out
#     of the ephemeral range, so nothing else can occupy them before the driver
#   - optional: speed up the GRUB boot (hide the menu, GRUB_TIMEOUT=0)
#   - build ~/tools (colcon, one workspace: the gripper and the tool macros), plus
#     root-owned copies of rg6_moveit_patch (boot service) and rg6_grip_bridge.py
#     + its linkage table (the gripper service) under /usr/local/bin
#   - build ~/husky (colcon, one workspace): the URDF extras robot.yaml addresses
#     under platform.extras.urdf, husky_bringup, the launch robot.yaml starts under
#     platform.extras.launch, the lidars' macros, husky_lidar, husky_navigation
#     and husky_ur_state; robot.yaml lists both install spaces
#   - root-owned copies of patch_physics, patch_realsense, patch_ride_height
#     and patch_platform_visuals (all this repo) under /usr/local/bin,
#     likewise for the boot service
#   - optional: clearpath-custom-ur-dashboard.service: starts the ur_robot_driver
#     dashboard_client (power_on/brake_release/unlock_protective_stop/restart_safety)
#     at boot
#   - optional: clearpath-custom-ur-state-manager.service: starts the state
#     manager out of the husky workspace
#     (prepare/recover/power_off) at boot
#     (including the extra controllers --inactive, which ur_state_manager switches --
#     part of the same launch, no separate arm-controllers unit)
#   - optional: clearpath-custom-manipulators-watchdog.timer: restarts
#     clearpath-manipulators.service when the arm is powered up LONG after the
#     boot (ros2_control does not retry the HW activation that failed once ->
#     the driver stays dead). It checks for "arm pingable, but
#     robot_program_running does not publish" and restarts ONCE. Installs the
#     SIGINT stop drop-in on clearpath-manipulators.service along with it.
#   - clearpath-custom-joint-states.service: the arm and gripper relay back onto
#     the platform bus
#   - optional: the lidar's apt packages (rslidar_sdk, pointcloud_to_laserscan, and geometric_shapes for the self
#     filter's bodies).  Clearpath's
#     clearpath-platform-extras service starts the chain itself, from robot.yaml's platform.extras.launch; a
#     clearpath-custom-lidar.service found installed is taken out, it would start a second driver
#   - optional: Nav2 on the robot -- its apt packages, clearpath-custom-navigation@slam|amcl.service (started on
#     demand by task robot:nav, never at boot) and the sudoers drop-in that lets the user start and stop it
#   - optional: clearpath-custom-manipulator-diagnostics.service: UR5 + RG6 as
#     diagnostic_msgs for the Clearpath aggregator (Cockpit, diagnostics_agg)
#   - optional: mask ds4drv.service (a PS4 pad driver this robot does not use;
#     its virtual pad takes a joystick slot, and a mere disable does not hold)
#   - optional: the D-Bus policy of husky_bt_joy, the BlueZ agent that lets
#     Echo for Android pair as the robot's Bluetooth joystick (HID only, inside
#     a window the app opens over bt_joy/open_pairing).  Started by
#     clearpath-platform-extras from robot.yaml's platform.extras.launch where
#     the policy is; a bt-joy-pairing copy or a
#     clearpath-custom-bt-joy.service found installed is taken out
#   - clearpath-custom-rg6-grip-bridge.service: commands the RG6 over XML-RPC to
#     the OnRobot URCap and publishes the finger joint plus the gripper state
#   - optional: the cockpit-ros2-diagnostics fork with the manipulator panel to
#     /usr/local/share/cockpit (shadows the apt plugin under /usr/share)
#   - optional: the cockpit-tools page "Roboter-Werkzeuge" to
#     /usr/local/share/cockpit (offboard-lite container + VNC; a menu entry
#     of its own, it shadows nothing)
#
# Note on robot.yaml: the repo is the single source of truth,
#   /etc/clearpath/robot.yaml is a SYMLINK onto it. So maintain changes in the
#   repo clone - they take effect immediately (clearpath-robot-check restarts
#   the stack when the content changes).
#
# Invocation (sudo is acquired when needed):
#   bash install-clearpath-custom-setup.sh         # interactive (asks when
#                                                    changes are already
#                                                    active or differ)
#   bash install-clearpath-custom-setup.sh -y      # answer every question with "yes"
#   bash install-clearpath-custom-setup.sh --verify # ONLY check: hashes the
#                                                     rolled-out copies against
#                                                     the checkout, changes
#                                                     nothing, needs no root
#
# The repo URL (HUSKY_REPO_URL) sits in the configuration block below; a fork changes it there.
#
# Idempotent: runnable any number of times.  It installs apt packages only while a simulation shows nothing but
# new packages (chrony alone may replace systemd-timesyncd).
#
# NOT here: the UR kinematics calibration. It is tools/ur-calibrate.sh -- see the section further down that says why.

set -euo pipefail

# ---- configuration ---------------------------------------------------------
# Everything this installer builds or deploys comes from the husky clone (this installer, robot.yaml, the deployed
# scripts, the husky workspace) and the tools clone (the gripper and tool macros MARWIN 5 shares).
HUSKY_REPO_URL="https://github.com/CLAIRLab-HAW/husky.git"
TOOLS_REPO_URL="https://github.com/CLAIRLab-HAW/tools.git"
# read_robot_values ROBOT_YAML: the UR control box, the robot's namespace and the arms' under it, out of robot.yaml as
# the Ansible filter reads them; the templates under systemd/ name them as @ARM_ROBOT_IP@, @ROBOT_NS@ and @MANIP_NS@.
# Called once the checkout is there and pulled: an installer fetched alone has no robot.yaml beside it.
read_robot_values() {
    # shellcheck disable=SC2034  # read only through render_template's ${!var}, which shellcheck cannot follow
    read -r ARM_ROBOT_IP ROBOT_NS < <(python3 - "$1" <<'PY'
import ipaddress, re, sys, yaml
config = yaml.safe_load(open(sys.argv[1]))
namespace = config["system"]["ros2"]["namespace"]
if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", namespace):
    raise SystemExit(f"invalid ROS namespace {namespace!r} in {sys.argv[1]}")
print(ipaddress.IPv4Address(config["manipulators"]["arms"][0]["robot_ip"]), namespace)
PY
    )
    # shellcheck disable=SC2034  # as above
    MANIP_NS="/${ROBOT_NS}/manipulators"
}
BIN_DIR="/usr/local/bin"
PY_PATH="${BIN_DIR}/clearpath-custom-setup.py"
UNIT_NAME="clearpath-custom-setup.service"
UNIT_PATH="/etc/systemd/system/${UNIT_NAME}"

# RG6 gripper bridge: commands the gripper over XML-RPC to the OnRobot URCap (block further down).  The names sit
# up here because --verify reads them and exits before that block: under 'set -u' a later definition is an abort.
RG6_BRIDGE_BIN="${BIN_DIR}/rg6-grip-bridge"
RG6_BRIDGE_WRAPPER="${BIN_DIR}/rg6-grip-bridge-wrapper"
RG6_BRIDGE_UNIT="clearpath-custom-rg6-grip-bridge.service"
RG6_BRIDGE_UNIT_PATH="/etc/systemd/system/${RG6_BRIDGE_UNIT}"
# Root-owned copy of the rg6_moveit_patch tool (see the copy step after the rg6 build). The boot service
# clearpath-custom-setup (root) calls ONLY this copy - never the user-writable workspace directly.
RG6_MOVEIT_PATCH_BIN="${BIN_DIR}/rg6-moveit-patch"
# ... and the model config it reads the "open" angle from, beside it: the copy cannot find rg6_description's share
# relative to itself, and the boot service has no AMENT_PREFIX_PATH (R95).  The service passes it as --model-config.
RG6_MODEL_CONFIG_DST="${BIN_DIR}/rg6_v2.yaml"
# The other patchers are scripts of THIS repo and take the ordinary repo_file route -- not rg6_tool_src, which
# resolves against a foreign workspace.  Each file's header says what it edits; the offboard image runs the same files,
# so a difference between the robot's URDF and the container's never comes from a fix that ran on one side only.
PHYSICS_PATCH_BIN="${BIN_DIR}/physics-patch"
REALSENSE_PATCH_BIN="${BIN_DIR}/realsense-patch"
RIDE_HEIGHT_PATCH_BIN="${BIN_DIR}/ride-height-patch"
PLATFORM_VISUALS_PATCH_BIN="${BIN_DIR}/platform-visuals-patch"
# Copies under retired names: removed where installed, once the boot service calls none of them (see below).
RETIRED_PATCH_BINS="${BIN_DIR}/urdf-physics-patch ${BIN_DIR}/sensor-mesh-uri-patch ${BIN_DIR}/a200-look-patch"

# Files of the tools workspace rather than setup/, taken from its build or straight from its sources.  One resolver:
# a second copy of these paths is the drift --verify exists to catch.  The bridge finds its linkage table beside
# itself, so the install rules put the table into lib/rg6_control, not share/.
rg6_tool_src() {
    _cand=""
    # The third: rg6_moveit_patch is installed as a command, but its source carries .py.
    for _cand in "${RG6_WS}/install/rg6_control/lib/rg6_control/$1" \
                 "${RG6_WS}/src/rg6_control/scripts/$1" \
                 "${RG6_WS}/src/rg6_control/scripts/$1.py" \
                 "${RG6_WS}/install/rg6_description/share/rg6_description/config/$1" \
                 "${RG6_WS}/src/rg6_description/config/$1"; do
        [ -f "${_cand}" ] && { printf '%s' "${_cand}"; return 0; }
    done
    return 0
}

# The files the UR arm reads by path, one per line, as <robot.yaml> names them: the kinematics calibration and the
# RTDE input recipe.  Both live in the checkout and are read straight out of it, so nothing is copied -- and the
# paths come out of robot.yaml instead of being spelled here a second time.
arm_files() {
    sed -En 's/^[[:space:]-]*(kinematics_parameters_file|input_recipe_filename):[[:space:]]*"?([^"[:space:]#]+).*/\2/p' \
        "$1"
}

# The octomap feed starts under robot.yaml's platform.extras.launch (husky_octomap_feed's octomap_feed.launch.py), like
# the lidar below. The custom unit, wrapper and copy named here would start a second feed: removed where installed.
RETIRED_OCTO_BIN="${BIN_DIR}/octomap-feed"
RETIRED_OCTO_WRAPPER="${BIN_DIR}/octomap-feed.sh"
RETIRED_OCTO_UNIT="clearpath-custom-octomap-feed.service"
RETIRED_OCTO_UNIT_PATH="/etc/systemd/system/${RETIRED_OCTO_UNIT}"

# The lidar starts under robot.yaml's platform.extras.launch, in Clearpath's clearpath-platform-extras service.  This
# custom unit and wrapper start the same chain; the lidar block takes them out where installed, since beside the
# extras launch they would start a second rslidar_sdk_node on the same UDP ports.
RETIRED_LIDAR_WRAPPER="${BIN_DIR}/lidar.sh"
RETIRED_LIDAR_UNIT="clearpath-custom-lidar.service"
RETIRED_LIDAR_UNIT_PATH="/etc/systemd/system/${RETIRED_LIDAR_UNIT}"

# Manipulator diagnostics: UR mode, safety, external control and the RG6 state as diagnostic_msgs on /diagnostics,
# which the Clearpath diagnostic_aggregator reads; only then does the manipulator appear in diagnostics_agg (Cockpit,
# rqt_robot_monitor).  The matching analyzer block comes from robot.yaml.
MD_WRAPPER="${BIN_DIR}/manipulator-diagnostics.sh"
MD_UNIT="clearpath-custom-manipulator-diagnostics.service"
MD_UNIT_PATH="/etc/systemd/system/${MD_UNIT}"
# The node is husky_manipulator_diagnostics, built with ~/husky; a root-owned copy of it is taken out where installed,
# so only the workspace's runs.
RETIRED_MD_BIN="${BIN_DIR}/manipulator-diagnostics"

# Bluetooth joystick pairing: a BlueZ agent and ROS service, so Echo for Android pairs as the robot's gamepad without
# a shell (husky_bt_joy's pairing.py says why it is gated).  bt_joy.launch.py starts the agent only where this D-Bus
# policy lets the robot user talk to org.bluez: the policy is the opt-in.  The RETIRED_* copies go where installed.
BT_JOY_DBUS_POLICY="/etc/dbus-1/system.d/clearpath-custom-bt-joy.conf"
RETIRED_BT_JOY_BIN="${BIN_DIR}/bt-joy-pairing"
RETIRED_BT_JOY_WRAPPER="${BIN_DIR}/bt-joy-pairing.sh"
RETIRED_BT_JOY_UNIT="clearpath-custom-bt-joy.service"
RETIRED_BT_JOY_UNIT_PATH="/etc/systemd/system/${RETIRED_BT_JOY_UNIT}"

# Cockpit plugin, the cockpit-ros2-diagnostics fork with the manipulator panel.  Cockpit searches /usr/local/share
# before /usr/share, so the fork shadows the apt package and deleting the directory brings the original back.  The
# directory name MUST be 'ros2-diagnostics' (package.json "name"), or it appears as a second menu entry.
CKPT_PKG_DIR="/usr/local/share/cockpit/ros2-diagnostics"

# Cockpit page "Roboter-Werkzeuge" (cockpit-tools): static files, no build, under a name no apt package has, so it
# shadows nothing.  The prefix goes to the page's own install.sh, which appends share/cockpit/robot-tools: the
# target it writes and the target --verify measures are one value.
CRT_PREFIX="/usr/local"
CRT_PKG_DIR="${CRT_PREFIX}/share/cockpit/robot-tools"

# UR dashboard_client: Clearpath does NOT start it in the headless setup, but
# it provides power_on/brake_release/unlock_protective_stop/restart_safety/get_*_mode.
# No build needed (comes from ros-jazzy-ur-robot-driver). robot_ip = UR control box.
UR_DASH_WRAPPER="${BIN_DIR}/ur-dashboard.sh"
UR_DASH_UNIT="clearpath-custom-ur-dashboard.service"
UR_DASH_UNIT_PATH="/etc/systemd/system/${UR_DASH_UNIT}"

# ur-state-manager: prepare/recover/power_off services for the arm.
# Built (like rg6) and started by a boot service. Needs the
# dashboard_client (clearpath-custom-ur-dashboard.service) -> starts the launch with start_dashboard_client:=false.
USM_WRAPPER="${BIN_DIR}/ur-state-manager.sh"
USM_UNIT="clearpath-custom-ur-state-manager.service"
USM_UNIT_PATH="/etc/systemd/system/${USM_UNIT}"

# joint-states: relays of the clean arm/gripper source topics back onto the platform/joint_states bus (for RSP +
# move_group). Uses the rg6 workspace (gripper_control joint_states.launch.py), no build of its own.
JS_WRAPPER="${BIN_DIR}/joint-states.sh"
JS_UNIT="clearpath-custom-joint-states.service"
JS_UNIT_PATH="/etc/systemd/system/${JS_UNIT}"

# navigation: Nav2 on the robot, husky_navigation's launch -- a template unit, the instance is the localization
# (slam | amcl).  Started on demand, never at boot; the sudoers drop-in lets the user start and stop it over ssh.
NAV_WRAPPER="${BIN_DIR}/navigation.sh"
NAV_UNIT="clearpath-custom-navigation@.service"
NAV_UNIT_PATH="/etc/systemd/system/${NAV_UNIT}"
NAV_SUDOERS_PATH="/etc/sudoers.d/clearpath-custom-navigation"
# The map AMCL drives against, in husky_navigation/maps (R36).
# shellcheck disable=SC2034  # read only through render_template's ${!var}, which shellcheck cannot follow
NAV_MAP="labor.yaml"
# Nav2 as the plant-mock image carries it (deploy/offboard/a200/Dockerfile), from the same pinned snapshot, so apt
# adds only new packages.
NAV_APT=(ros-jazzy-nav2-bringup ros-jazzy-nav2-amcl ros-jazzy-nav2-map-server ros-jazzy-slam-toolbox
    ros-jazzy-spatio-temporal-voxel-layer)

# manipulators watchdog: a UR powered up long after boot, or a clearpath-robot restart while the old external control
# instance holds the reverse socket, fails the one-shot ros2_control HW activation, and nothing retries it.  The
# header of scripts/manipulators_watchdog.sh says how it detects that and restarts clearpath-manipulators once.
WD_BIN="${BIN_DIR}/manipulators-watchdog.sh"
WD_UNIT="clearpath-custom-manipulators-watchdog.service"
WD_UNIT_PATH="/etc/systemd/system/${WD_UNIT}"
WD_TIMER="clearpath-custom-manipulators-watchdog.timer"
WD_TIMER_PATH="/etc/systemd/system/${WD_TIMER}"
# SIGINT stop drop-in for clearpath-manipulators.service: a clean driver shutdown instead of ignoring SIGTERM for 90 s
# while the reverse socket stays held.  It layers over /usr/lib/systemd/system/clearpath-manipulators.service, so it
# survives Clearpath package updates.
WD_MANIP_DROPIN_DIR="/etc/systemd/system/clearpath-manipulators.service.d"
WD_MANIP_DROPIN="${WD_MANIP_DROPIN_DIR}/override.conf"
# Stop bound for clearpath-platform-extras, which runs the lidar, the pairing and the octomap feed (see the template).
EXTRAS_DROPIN_DIR="/etc/systemd/system/clearpath-platform-extras.service.d"
EXTRAS_DROPIN="${EXTRAS_DROPIN_DIR}/override.conf"
# Stop bound for Clearpath's clearpath-platform (see the template).
PLATFORM_DROPIN_DIR="/etc/systemd/system/clearpath-platform.service.d"
PLATFORM_DROPIN="${PLATFORM_DROPIN_DIR}/override.conf"

# robot.yaml: the git repo is the single source of truth. /etc/clearpath/robot.yaml
# is a symlink onto the clone, so a 'git pull' takes effect immediately.
ROBOT_YAML_PATH="/etc/clearpath/robot.yaml"
#: The versioned original, the symlink target.  Repo-relative under config/, with the other files that are data
#: rather than code.
ROBOT_YAML_REL="config/robot.yaml"
# ---------------------------------------------------------------------------

# --- arguments -------------------------------------------------------------
#   -y/--yes   answers every question with "yes"
#   --verify   hashes the rolled-out artefacts against the checkout and EXITS.
#              Read only -- hence evaluated BEFORE the root re-exec, so that a
#              quick look does not ask for sudo.
ASSUME_YES=0
DO_VERIFY=0
for _a in "$@"; do
    case "$_a" in
        -y|--yes) ASSUME_YES=1 ;;
        --verify) DO_VERIFY=1 ;;
    esac
done

# Only the roll-out run needs root, --verify does not.
if [ "$DO_VERIFY" -eq 0 ] && [ "$(id -u)" -ne 0 ]; then
    echo "Need root privileges - restarting via sudo ..."
    exec sudo -- bash "$0" "$@"
fi

# unit_exists NAME -> 0 when systemd knows the unit. Not "systemctl list-unit-files | grep -q": under pipefail grep -q
# leaves at its first match, systemctl dies of SIGPIPE and the pipeline counts as failed.
unit_exists() {
    systemctl cat "$1" >/dev/null 2>&1
}

# confirm "question" -> 0 (yes) / 1 (no).
#   -y            -> always yes
#   no console    -> no (non-interactive, overwrite nothing) -> does NOT hang
#   timeout 60 s  -> no (prevents waiting forever)
# The prompt deliberately goes straight to /dev/tty (visible!), not to stderr.
confirm() {
    local _ans
    [ "$ASSUME_YES" -eq 1 ] && return 0
    # Is /dev/tty really openable? (test the open, not just the permissions)
    if ! { true < /dev/tty; } 2>/dev/null; then
        echo "    (no interactive console ─▶ skipped; force it with -y)"
        return 1
    fi
    printf '%s [y/N] ' "$1" > /dev/tty
    if ! read -r -t 60 _ans < /dev/tty; then
        printf '\n    (no input/timeout ─▶ skipped)\n' > /dev/tty
        return 1
    fi
    case "$_ans" in [jJyY]*) return 0 ;; *) return 1 ;; esac
}

# Rotate timestamped backups ("<file>.bak.<timestamp>"): keep only the KEEP
# newest ones (default 5). Never fatal (empty glob etc.) -> safe under set -e.
prune_backups() {
    local file="$1" keep="${2:-5}"
    # shellcheck disable=SC2012  # `ls -t` sorts by mtime, which is the point
    # here; `find` cannot sort by time without a sort pipeline of its own, and
    # the names are our own timestamps -- no exotic characters to mishandle.
    ls -1t "${file}".bak.* 2>/dev/null | tail -n "+$((keep + 1))" | xargs -r rm -f -- || true
}

# The real user (for the workspace build), not root:
REAL_USER="${SUDO_USER:-robot}"
USER_HOME="$(getent passwd "$REAL_USER" | cut -d: -f6)"
# Every workspace is a directory of one of the two clones.  Up here and NOT next to their blocks further down,
# because --verify reads SETUP_WS, RG6_WS and CRT_WS and exits long before those blocks.
HUSKY_WS="${USER_HOME}/husky"
TOOLS_WS="${USER_HOME}/tools"
SETUP_WS="${HUSKY_WS}/setup"   # versioned robot.yaml (symlink target)
# Each clone is ONE colcon workspace (src/<package>), and robot.yaml lists the two install spaces; do not move them
# without moving them there.  RG6_WS names the tools workspace by what this installer takes out of it.
RG6_WS="${TOOLS_WS}"
CKPT_WS="${HUSKY_WS}/cockpit-diagnostics"
CRT_WS="${HUSKY_WS}/cockpit-tools"   # the Cockpit page "Roboter-Werkzeuge"
# The colcon builds see ROS and nothing else.  /etc/clearpath/setup.bash also sources the workspaces robot.yaml
# lists, and colcon writes every workspace sourced at build time into the new install/setup.sh as an underlay: a
# workspace would chain itself, and any stale one, onto AMENT_PREFIX_PATH.
ROS_SETUP="/opt/ros/jazzy/setup.bash"

# Find a file of THIS repo: next to the script, then the clone SETUP_WS, only then GitHub main.  Run standalone,
# "$(dirname "$0")" is any directory, and local goes before GitHub or main silently overwrites a checked-out state (R6).
# Prints the path; a return != 0 means "not found anywhere", and the caller decides between warning and abort.
repo_file() {
    local rel="$1" candidate tmp url
    for candidate in "$(dirname "$0")/${rel}" "${SETUP_WS}/${rel}"; do
        if [ -f "$candidate" ]; then
            printf '%s\n' "$candidate"
            return 0
        fi
    done
    # curl OR wget: the documented install path is a wget of this one file, so a machine that has wget but no curl
    # is exactly the machine that gets here.
    tmp="$(mktemp)"
    url="https://raw.githubusercontent.com/CLAIRLab-HAW/husky/refs/heads/main/setup/${rel}"
    if command -v curl >/dev/null 2>&1; then
        curl -fsSL --connect-timeout 5 --max-time 30 "$url" -o "$tmp" && {
            printf '%s\n' "$tmp"; return 0; }
    elif command -v wget >/dev/null 2>&1; then
        wget -q --timeout=30 --tries=2 -O "$tmp" "$url" && {
            printf '%s\n' "$tmp"; return 0; }
    fi
    rm -f "$tmp"
    return 1
}

# A required file repo_file cannot produce is fatal here, not later as a unit without an ExecStart.  CALL IT AS AN
# ASSIGNMENT ('SRC="$(require_repo_file x)"'): 'exit 1' leaves only the subshell, and set -e stops the run on the
# failed assignment; as an argument to a command the empty string is passed on and the run continues.
require_repo_file() {
    local rel="$1" path
    if ! path="$(repo_file "$rel")"; then
        echo "ERROR: ${rel} is required, and none of the three sources had it:" >&2
        echo "       - not next to this script ($(dirname "$0"))" >&2
        echo "       - not in the checkout (${SETUP_WS})" >&2
        echo "       - and github.com/CLAIRLab-HAW/husky (main, setup/) did" >&2
        echo "         not serve it -- unreachable, or the file is not on main yet." >&2
        echo "       Clone the repo and run the installer out of it, or push the" >&2
        echo "       file to main first." >&2
        exit 1
    fi
    printf '%s\n' "$path"
}

# Units, drop-ins and wrappers are templates of this repo (systemd/*.in), not heredocs, so editors, systemd-analyze and
# --verify see real files.  Every @NAME@ becomes this run's variable NAME; a @NAME@ without a variable is fatal, since a
# unit with a literal @REAL_USER@ in User= fails only at its start, long after this run said "OK".
render_template() {
    local src="$1" text var
    text="$(cat "$src")"
    for var in $(grep -o '@[A-Z_][A-Z0-9_]*@' "$src" | tr -d @ | sort -u); do
        if [ -z "${!var+set}" ]; then
            echo "ERROR: ${src} names @${var}@, and this installer has no variable ${var}." >&2
            return 1
        fi
        # Only the inner quotes: since bash 5.2 an unquoted & in the replacement stands for the match, and inside
        # outer quotes the inner ones land in the unit as literal characters (User="robot"; 3.2 and 5.3 measured).
        text=${text//"@${var}@"/"${!var}"}
    done
    printf '%s\n' "$text"
}

# install_template REL DST MODE: renders systemd/<REL> to DST, root-owned.  Call it plainly, not in a condition:
# the abort of require_repo_file and render_template reaches the installer only through 'set -e'.
install_template() {
    local src tmp
    src="$(require_repo_file "$1")"
    tmp="$(mktemp)"
    render_template "$src" > "$tmp"
    install -m "$3" -o root -g root "$tmp" "$2"
    rm -f "$tmp"
}

# --- --verify: the rolled-out copies against the checkout ------------------
# Root-owned copies hang off no git, so only measuring tells whether they match (the octomap_feed drift, R6).  Local
# only, never GitHub main: the question is whether what stands here runs.  Read only; 1 = any deviation or gap.
verify_deployments() {
    local rc=0 entry dst rel src candidate h_dst h_src status
    local -a MANIFEST=(
        "${PY_PATH}|scripts/boot_patches.py"
        "${WD_BIN}|scripts/manipulators_watchdog.sh"
        "${PHYSICS_PATCH_BIN}|scripts/patch_physics.py"
        "${REALSENSE_PATCH_BIN}|scripts/patch_realsense.py"
        "${RIDE_HEIGHT_PATCH_BIN}|scripts/patch_ride_height.py"
        "${PLATFORM_VISUALS_PATCH_BIN}|scripts/patch_platform_visuals.py"
        # Templates: hashed as this run renders them.
        "${UNIT_PATH}|systemd/clearpath-custom-setup.service.in"
        "${UR_DASH_WRAPPER}|systemd/ur-dashboard.sh.in"
        "${UR_DASH_UNIT_PATH}|systemd/clearpath-custom-ur-dashboard.service.in"
        "${USM_WRAPPER}|systemd/ur-state-manager.sh.in"
        "${USM_UNIT_PATH}|systemd/clearpath-custom-ur-state-manager.service.in"
        "${WD_UNIT_PATH}|systemd/clearpath-custom-manipulators-watchdog.service.in"
        "${WD_TIMER_PATH}|systemd/clearpath-custom-manipulators-watchdog.timer.in"
        "${WD_MANIP_DROPIN}|systemd/clearpath-manipulators.service.d/override.conf.in"
        "${EXTRAS_DROPIN}|systemd/clearpath-platform-extras.service.d/override.conf.in"
        "${PLATFORM_DROPIN}|systemd/clearpath-platform.service.d/override.conf.in"
        "${JS_WRAPPER}|systemd/joint-states.sh.in"
        "${JS_UNIT_PATH}|systemd/clearpath-custom-joint-states.service.in"
        "${NAV_WRAPPER}|systemd/navigation.sh.in"
        "${NAV_UNIT_PATH}|systemd/clearpath-custom-navigation@.service.in"
        "${NAV_SUDOERS_PATH}|systemd/clearpath-custom-navigation.sudoers.in"
        "${MD_WRAPPER}|systemd/manipulator-diagnostics.sh.in"
        "${MD_UNIT_PATH}|systemd/clearpath-custom-manipulator-diagnostics.service.in"
        "${RG6_BRIDGE_WRAPPER}|systemd/rg6-grip-bridge-wrapper.in"
        "${RG6_BRIDGE_UNIT_PATH}|systemd/clearpath-custom-rg6-grip-bridge.service.in"
    )
    echo "=== --verify: rolled-out copies against the checkout ==="
    for entry in "${MANIFEST[@]}"; do
        dst="${entry%%|*}"
        rel="${entry##*|}"
        src=""
        for candidate in "$(dirname "$0")/${rel}" "${SETUP_WS}/${rel}"; do
            [ -f "$candidate" ] && { src="$candidate"; break; }
        done
        if [ ! -f "$dst" ]; then
            status="NOT-DEPLOYED"; rc=1
        elif [ -z "$src" ]; then
            status="SOURCE-MISSING"; rc=1
        else
            h_dst="$(sha256sum "$dst" | cut -d" " -f1)"
            case "$rel" in
                *.in) h_src="$(render_template "$src" | sha256sum | cut -d" " -f1)" ;;
                *) h_src="$(sha256sum "$src" | cut -d" " -f1)" ;;
            esac
            if [ "$h_dst" = "$h_src" ]; then status="OK"; else status="DEVIATION"; rc=1; fi
        fi
        printf "  %-16s %-46s ◀─ %s\n" "$status" "$dst" "${src:-${rel} (not found)}"
    done

    # The files from the rg6 workspace instead of setup/ take their own resolver; the manifest run above would never
    # find them.
    for entry in "rg6_moveit_patch|${RG6_MOVEIT_PATCH_BIN}" \
                 "rg6_v2.yaml|${RG6_MODEL_CONFIG_DST}" \
                 "rg6_grip_bridge.py|${RG6_BRIDGE_BIN}" \
                 "rg6_finger_kinematics.json|${BIN_DIR}/rg6_finger_kinematics.json"; do
        rel="${entry%%|*}"
        dst="${entry##*|}"
        src="$(rg6_tool_src "$rel")"
        if [ ! -f "$dst" ]; then
            status="NOT-DEPLOYED"; rc=1
        elif [ -z "$src" ]; then
            # Not an error: the workspace does not have to be built on the robot.
            status="SOURCE-MISSING"
        elif [ "$(sha256sum "$dst" | cut -d" " -f1)" = "$(sha256sum "$src" | cut -d" " -f1)" ]; then
            status="OK"
        else
            status="DEVIATION"; rc=1
        fi
        printf "  %-16s %-46s ◀─ %s\n" "$status" "$dst" "${src:-${RG6_WS} (not built)}"
    done

    # The Cockpit page has its own install.sh, so its own candidates (this checkout, then the robot's clone), and its
    # file list is READ from that install.sh's FILES=(...): a copy here would drift like the copies measured above.
    # Measured at all because a stale page looks installed (R28).
    local crt_src="" crt_files="" crt_bad="" f
    for candidate in "$(dirname "$0")/../cockpit-tools" "$CRT_WS"; do
        [ -f "${candidate}/install.sh" ] && { crt_src="$candidate"; break; }
    done
    if [ ! -d "$CRT_PKG_DIR" ]; then
        status="NOT-DEPLOYED"; rc=1
    elif [ -z "$crt_src" ]; then
        status="SOURCE-MISSING"; rc=1
    else
        crt_files="$(sed -n 's/^FILES=(\(.*\))[[:space:]]*$/\1/p' "${crt_src}/install.sh")"
        if [ -z "$crt_files" ]; then
            # Not "everything matches": the list could not be read, so nothing
            # was compared.  Silence here would read as a green result.
            status="SOURCE-MISSING"; rc=1
            crt_bad="FILES=(...) not readable in ${crt_src}/install.sh"
        else
            status="OK"
            # Deliberate word splitting -- crt_files is one line of names.
            for f in $crt_files; do
                if [ ! -f "${CRT_PKG_DIR}/${f}" ] || [ ! -f "${crt_src}/${f}" ]; then
                    crt_bad="${crt_bad}${crt_bad:+ }${f}"
                elif [ "$(sha256sum "${CRT_PKG_DIR}/${f}" | cut -d" " -f1)" \
                     != "$(sha256sum "${crt_src}/${f}" | cut -d" " -f1)" ]; then
                    crt_bad="${crt_bad}${crt_bad:+ }${f}"
                fi
            done
            if [ -n "$crt_bad" ]; then status="DEVIATION"; rc=1; fi
        fi
    fi
    printf "  %-16s %-46s ◀─ %s\n" "$status" "$CRT_PKG_DIR" \
           "${crt_src:-${CRT_WS} (not found)}"
    if [ -n "$crt_bad" ]; then
        printf "  %-16s %s\n" "" "└─ ${crt_bad}"
    fi

    # The arm's files are not copies but read where they are, so there is nothing to hash: each has to exist, and
    # the generated description has to name it.  The Clearpath generator rewrites robot.urdf.xacro only when the
    # stack starts, so after a path change in robot.yaml it names the old file until then (NOT-GENERATED).
    local ry="" xacro="/etc/clearpath/robot.urdf.xacro" arm_file
    for candidate in "$(dirname "$0")/${ROBOT_YAML_REL}" "${SETUP_WS}/${ROBOT_YAML_REL}"; do
        [ -f "$candidate" ] && { ry="$candidate"; break; }
    done
    if [ -z "$ry" ]; then
        printf "  %-16s %-46s ◀─ %s\n" "SOURCE-MISSING" "(the arm's files)" "${ROBOT_YAML_REL} (not found)"; rc=1
    else
        while IFS= read -r arm_file; do
            if [ ! -f "$arm_file" ]; then
                status="MISSING"; rc=1
            elif ! grep -qF "\"${arm_file}\"" "$xacro" 2>/dev/null; then
                status="NOT-GENERATED"; rc=1
            else
                status="OK"
            fi
            printf "  %-16s %-46s ◀─ %s\n" "$status" "$arm_file" "$ry"
        done < <(arm_files "$ry")
    fi

    if [ "$rc" -eq 0 ]; then
        echo "  ─▶ everything matches."
    else
        echo "  ─▶ DEVIATIONS. An installer run brings the copies to the checkout state."
    fi
    return "$rc"
}

if [ "$DO_VERIFY" -eq 1 ]; then
    read_robot_values "${SETUP_WS}/${ROBOT_YAML_REL}"
    verify_deployments && exit 0 || exit 1
fi

# --- clone husky and tools -- FIRST -------------------------------------------
# Every block below resolves against this checkout (repo_file, the colcon builds, the Cockpit blocks); an installer
# fetched alone by wget has nothing next to it.  The robot.yaml symlink waits until after the builds (see there).
ROBOT_YAML_SRC="${SETUP_WS}/${ROBOT_YAML_REL}"
# Freeze robot.yaml for this run: a pull that changes it restarts the stack at once (clearpath-robot-check) against
# workspaces not yet rebuilt, and the extras launch fails with "package ... not found".  A copy with the same content
# keeps the md5; the symlink block after the builds puts the link back, and that is when the stack restarts.
ROBOT_YAML_FROZEN=0
say_if_still_frozen() {
    [ "$ROBOT_YAML_FROZEN" = 1 ] && [ ! -L "$ROBOT_YAML_PATH" ] || return 0
    echo "NOTE: ${ROBOT_YAML_PATH} is still this run's frozen copy (it ended before the symlink block)." >&2
    echo "      Pulls do not reach the robot until the installer runs through once more." >&2
}
if [ -L "$ROBOT_YAML_PATH" ] && [ -e "$ROBOT_YAML_PATH" ]; then
    cp "$ROBOT_YAML_PATH" "${ROBOT_YAML_PATH}.frozen" && mv -f "${ROBOT_YAML_PATH}.frozen" "$ROBOT_YAML_PATH" \
        && ROBOT_YAML_FROZEN=1
    trap say_if_still_frozen EXIT
fi
for clone in "${HUSKY_WS}|${HUSKY_REPO_URL}" "${TOOLS_WS}|${TOOLS_REPO_URL}"; do
    ws="${clone%%|*}"; url="${clone#*|}"
    echo ">>> $(basename "$ws") to ${ws} (user ${REAL_USER})"
    if [ -d "${ws}/.git" ]; then
        sudo -u "$REAL_USER" git -C "$ws" pull --ff-only || echo "    WARN: git pull failed, using the existing state"
    else
        sudo -u "$REAL_USER" git clone "$url" "$ws" || echo "    WARN: git clone failed"
    fi
done
read_robot_values "$ROBOT_YAML_SRC"
echo ">>> robot.yaml: arm ${ARM_ROBOT_IP}, namespace ${ROBOT_NS}"

# --- boot service clearpath-custom-setup: the config patcher ----------------
DO_BOOT=1
if unit_exists "$UNIT_NAME" && [ -f "$PY_PATH" ]; then
    confirm ">>> clearpath-custom-setup is already installed. Update?" || DO_BOOT=0
fi
if [ "$DO_BOOT" -eq 1 ]; then
echo ">>> Installing ${PY_PATH}"
install -d -m 0755 "$BIN_DIR"
# The patcher is a FILE in this repo, not a heredoc, so editors, syntax checks and tests see it; it takes the repo_file
# route of the other deployed scripts and --verify hashes it.  require_repo_file: without it the boot service would
# have no ExecStart.
PY_SRC="$(require_repo_file scripts/boot_patches.py)"
python3 -c "import sys; compile(open(sys.argv[1]).read(), sys.argv[1], 'exec')" "$PY_SRC" \
    || { echo "ERROR: $PY_SRC is not valid Python - refusing to deploy the patcher." >&2; exit 1; }
install -m 0755 -o root -g root "$PY_SRC" "$PY_PATH"
python3 "$PY_PATH" --selftest || echo "    WARN: selftest failed - installed anyway (check the logs)."

echo ">>> Installing ${UNIT_PATH}"
install_template systemd/clearpath-custom-setup.service.in "$UNIT_PATH" 0644
else
    echo ">>> clearpath-custom-setup: skipped (the existing installation stays)."
fi

# --- udev rules (managed block) --------------------------------------------
UDEV_FILE="/etc/udev/rules.d/99-husky.rules"
UDEV_BEGIN="# >>> clearpath-custom-setup (managed) >>>"
UDEV_END="# <<< clearpath-custom-setup (managed) <<<"

# Build the desired managed block (including markers) in a temp file
udev_block="$(mktemp)"
cat > "$udev_block" <<'UDEV_EOF'
# >>> clearpath-custom-setup (managed) >>>
# Custom rule for CH340/CH341 Serial-to-USB adapter
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="clearpath/prolific clearpath/prolific_$attr{devpath}", MODE="0666"

# Custom rule for FTDI Serial-to-USB adapter (Platform)
SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6001", ATTRS{serial}=="A994H1DB", SYMLINK+="clearpath/prolific clearpath/prolific_$attr{devpath}", MODE="0666"

# Custom rule for FTDI Serial-to-USB adapter (UM7)
SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6001", ATTRS{serial}=="A908RWEO", SYMLINK+="clearpath/um7", MODE="0666"

# The Xbox 360 wireless receiver's pad as input/xbox_pad, which robot.yaml's joy_node reads.  A name of its own, not
# js0: js0 goes to whichever joystick appears first -- ds4drv's virtual pad or the phone.
KERNEL=="js*", SUBSYSTEM=="input", ATTRS{idVendor}=="045e", ATTRS{idProduct}=="0719", SYMLINK+="input/xbox_pad", MODE="0666"

# A Bluetooth joystick (HID bus 0005) as input/bt_joy, which husky_bt_joy's joy_node reads: Echo for
# Android as the robot's gamepad.  The PS4 pad (Sony, 054C) is ds4drv's, which re-emits it on js0 -- skipped, or it
# would drive twice.
KERNEL=="js*", SUBSYSTEM=="input", KERNELS=="0005:054C:*", GOTO="bt_joy_end"
KERNEL=="js*", SUBSYSTEM=="input", KERNELS=="0005:*", SYMLINK+="input/bt_joy", MODE="0666"
LABEL="bt_joy_end"
# <<< clearpath-custom-setup (managed) <<<
UDEV_EOF

DO_UDEV=1
if [ -f "$UDEV_FILE" ] && grep -qF "$UDEV_BEGIN" "$UDEV_FILE"; then
    existing_udev="$(mktemp)"
    awk -v b="$UDEV_BEGIN" -v e="$UDEV_END" '$0==b{p=1} p{print} $0==e{p=0}' \
        "$UDEV_FILE" > "$existing_udev"
    if cmp -s "$existing_udev" "$udev_block"; then
        confirm ">>> The udev rules are already active and identical. Write them anyway?" || DO_UDEV=0
    else
        confirm ">>> The udev rules (managed block) differ. Overwrite?" || DO_UDEV=0
    fi
    rm -f "$existing_udev"
fi

if [ "$DO_UDEV" -eq 1 ]; then
    echo ">>> Writing udev rules to ${UDEV_FILE}"
    install -d -m 0755 /etc/udev/rules.d
    touch "$UDEV_FILE"
    tmp_udev="$(mktemp)"
    awk -v b="$UDEV_BEGIN" -v e="$UDEV_END" '
      $0==b {skip=1; next}
      $0==e {skip=0; next}
      !skip {print}
    ' "$UDEV_FILE" > "$tmp_udev"
    cat "$udev_block" >> "$tmp_udev"
    install -m 0644 "$tmp_udev" "$UDEV_FILE"
    rm -f "$tmp_udev"
    udevadm control --reload-rules
    udevadm trigger --subsystem-match=tty
    udevadm trigger --subsystem-match=input
    echo "    udev rules set and reloaded."
else
    echo ">>> udev rules: skipped."
fi
rm -f "$udev_block"

# --- protect the UR driver ports from ephemeral allocation ------------------
# ur_client_library binds fixed ports 50001-50004 inside the ephemeral range: a process that takes one first for an
# outgoing connection leaves the driver with "Address already in use".  An explicit bind() by the driver stays allowed.
SYSCTL_UR_PORTS="/etc/sysctl.d/10-ur-reserved-ports.conf"
echo ">>> Writing ${SYSCTL_UR_PORTS} (reserving UR ports 50001-50004)"
install -d -m 0755 /etc/sysctl.d
cat > "$SYSCTL_UR_PORTS" <<'SYSCTL_EOF'
# Take the UR driver ports (ur_client_library) out of the ephemeral allocation.
# Without this, any process can occupy 50001-50004 as a source port and the
# ur_robot_driver fails to bind ("Address already in use").
net.ipv4.ip_local_reserved_ports = 50001-50004
SYSCTL_EOF
chmod 0644 "$SYSCTL_UR_PORTS"
if sysctl -p "$SYSCTL_UR_PORTS" >/dev/null 2>&1; then
    echo "    active: $(cat /proc/sys/net/ipv4/ip_local_reserved_ports)"
else
    echo "    WARN: sysctl -p failed - it takes effect on the next boot at the latest."
fi

# --- netplan ---------------------------------------------------------------
NETPLAN_FILE="/etc/netplan/01-netcfg.yaml"
echo ">>> Writing netplan ${NETPLAN_FILE}"
install -d -m 0755 /etc/netplan
tmp_np="$(mktemp)"
cat > "$tmp_np" <<'NETPLAN_EOF'
network:
  version: 2
  renderer: NetworkManager
  ethernets:
    enp6s0:
      optional: true
      dhcp4: false
      dhcp6: false
      addresses:
        - 192.168.131.10/24
        - 192.168.1.102/24
      link-local: [ ]
NETPLAN_EOF
# 192.168.1.102 is where the RS16 sends, as it left the factory: it sits at 192.168.1.200 and asks every 2 s
# "who-has 192.168.1.102".  The second address on enp6s0 answers that without touching the sensor's configuration.
DO_NETPLAN=1
if [ -f "$NETPLAN_FILE" ] && cmp -s "$tmp_np" "$NETPLAN_FILE"; then
    echo "    netplan already up to date - no change."
    DO_NETPLAN=0
elif [ -f "$NETPLAN_FILE" ]; then
    confirm ">>> netplan ${NETPLAN_FILE} differs. Overwrite (a backup is created)?" || DO_NETPLAN=0
fi
if [ "$DO_NETPLAN" -eq 1 ]; then
    if [ -f "$NETPLAN_FILE" ]; then
        cp -a "$NETPLAN_FILE" "${NETPLAN_FILE}.bak.$(date +%Y%m%d%H%M%S)"
        prune_backups "$NETPLAN_FILE"
    fi
    install -m 0600 "$tmp_np" "$NETPLAN_FILE"
    command -v netplan >/dev/null 2>&1 && { netplan generate || echo "    WARN: netplan generate problem"; }
    echo "    netplan written (mode 0600). It takes effect at the next boot, or with 'sudo netplan apply'"
    echo "    (that re-establishes enp6s0 and drops the UR5's link for a moment -- with the arm at rest)."
else
    echo "    netplan: skipped."
fi
rm -f "$tmp_np"

# --- disable systemd-networkd ----------------------------------------------
# Only ask when networkd is active/enabled at all.
networkd_on=0
systemctl is-enabled systemd-networkd.service >/dev/null 2>&1 && networkd_on=1
systemctl is-active  systemd-networkd.service >/dev/null 2>&1 && networkd_on=1
DO_NETWORKD=1
if [ "$networkd_on" -eq 0 ]; then
    echo ">>> systemd-networkd is already inactive - no change."
    DO_NETWORKD=0
else
    confirm ">>> Disable systemd-networkd (in favour of NetworkManager)?" || DO_NETWORKD=0
fi
if [ "$DO_NETWORKD" -eq 1 ]; then
    echo ">>> Disabling systemd-networkd in favour of NetworkManager"
    if unit_exists NetworkManager.service; then
        systemctl enable NetworkManager.service 2>/dev/null || true
    fi
    for u in systemd-networkd.service systemd-networkd.socket systemd-networkd-wait-online.service; do
        if unit_exists "$u"; then
            systemctl disable "$u" 2>/dev/null || true
            echo "    disabled: $u"
        fi
    done
else
    echo ">>> systemd-networkd: skipped."
fi

# --- WiFi power save off -----------------------------------------------------
# Power save (Ubuntu's wifi.powersave = 3) bunches the 30 Hz teleop twists into gaps up to 267 ms, past the gateway's
# 0.25 s feed.  conf.d merges by file name, last wins: "zz-" sorts after Ubuntu's file, "99-" before it.  2 = off.
NM_POWERSAVE="/etc/NetworkManager/conf.d/zz-clair-wifi-powersave-off.conf"
echo ">>> Writing ${NM_POWERSAVE}"
install -d -m 0755 /etc/NetworkManager/conf.d
rm -f /etc/NetworkManager/conf.d/99-clair-wifi-powersave-off.conf
cat > "$NM_POWERSAVE" <<'NM_EOF'
# Written by install-clearpath-custom-setup.sh: no WiFi power save, or teleop and joint states arrive in bunches.
[connection]
wifi.powersave = 2
NM_EOF
chmod 0644 "$NM_POWERSAVE"
# NetworkManager reads it on a reload and applies it at the next connection; the cards that are up now are switched
# at once.
nmcli general reload conf 2>/dev/null || echo "    WARN: nmcli could not reload - the file counts from the next start."
for dev in /sys/class/net/wl*; do
    [ -e "$dev" ] || continue
    if iw dev "${dev##*/}" set power_save off 2>/dev/null; then
        echo "    ${dev##*/}: $(iw dev "${dev##*/}" get power_save)"
    else
        echo "    WARN: iw could not switch ${dev##*/} - it takes effect at the next connection."
    fi
done

# --- time sync: chrony against the HAW's NTP server ------------------------
# htpdate drifts 312 PPM (R69), NTP to the public pools is blocked here, ntp.haw-hamburg.de answers.  chrony replaces
# systemd-timesyncd (the one apt removal allowed) and htpdate goes off: two daemons steering one clock fight.
CHRONY_SOURCES="/etc/chrony/sources.d/clair-haw.sources"
DO_CHRONY=1
if [ -f "$CHRONY_SOURCES" ]; then
    confirm ">>> chrony is already set to ntp.haw-hamburg.de. Update?" || DO_CHRONY=0
else
    confirm ">>> Sync the clock with chrony against ntp.haw-hamburg.de (apt: chrony; htpdate off)?" || DO_CHRONY=0
fi
if [ "$DO_CHRONY" -eq 1 ]; then
    if ! dpkg -s chrony >/dev/null 2>&1; then
        echo ">>> apt: chrony (simulated first)"
        _sim="$(apt-get -s install chrony 2>/dev/null || true)"
        _risky="$(grep -E '^Remv |^Inst [^ ]+ \[|DOWNGRADED' <<<"$_sim" | grep -v '^Remv systemd-timesyncd ' || true)"
        if [ -n "$_risky" ]; then
            echo "    WARN: apt would remove, downgrade or upgrade more than systemd-timesyncd - nothing installed:"
            grep -E '^(Remv|Inst) ' <<<"$_sim" | sed 's/^/          /'
        else
            DEBIAN_FRONTEND=noninteractive apt-get install -y --no-upgrade chrony \
                || echo "    WARN: apt-get install failed."
        fi
    fi
    if dpkg -s chrony >/dev/null 2>&1; then
        install -d -m 0755 /etc/chrony/sources.d
        printf '%s\n' "# Written by install-clearpath-custom-setup.sh (R69): the NTP server this network passes." \
            "server ntp.haw-hamburg.de iburst prefer" > "$CHRONY_SOURCES"
        chmod 0644 "$CHRONY_SOURCES"
        if unit_exists htpdate.service; then
            systemctl disable --now htpdate.service 2>/dev/null || true
            echo "    htpdate: disabled"
        fi
        systemctl enable --now chrony.service 2>/dev/null || true
        chronyc reload sources >/dev/null 2>&1 || true
        echo "    chrony: $(systemctl is-active chrony.service); 'chronyc tracking' shows the offset once synced."
    else
        echo "    WARN: chrony is not installed - the clock stays with htpdate."
    fi
else
    echo ">>> chrony: skipped."
fi

# --- GRUB: fast boot (hide the menu, boot the 1st option directly) ---------
# Optional and OFF by default: a hidden menu makes recovery harder (holding SHIFT/ESC during boot still shows it).
GRUB_FILE="/etc/default/grub"
if [ ! -f "$GRUB_FILE" ]; then
    echo ">>> GRUB: ${GRUB_FILE} not present - skipped."
elif grep -qE '^GRUB_TIMEOUT_STYLE=hidden$' "$GRUB_FILE" && grep -qE '^GRUB_TIMEOUT=0$' "$GRUB_FILE"; then
    echo ">>> GRUB: already set to fast boot - no change."
elif confirm ">>> Speed up the GRUB boot (GRUB_TIMEOUT_STYLE=hidden, GRUB_TIMEOUT=0)?"; then
    cp -a "$GRUB_FILE" "${GRUB_FILE}.bak.$(date +%Y%m%d%H%M%S)"
    prune_backups "$GRUB_FILE"
    # Set GRUB_TIMEOUT_STYLE (replace an existing/commented line, else append)
    if grep -qE '^[#[:space:]]*GRUB_TIMEOUT_STYLE=' "$GRUB_FILE"; then
        sed -i -E 's|^[#[:space:]]*GRUB_TIMEOUT_STYLE=.*|GRUB_TIMEOUT_STYLE=hidden|' "$GRUB_FILE"
    else
        printf 'GRUB_TIMEOUT_STYLE=hidden\n' >> "$GRUB_FILE"
    fi
    # GRUB_TIMEOUT=0 (direct boot); does NOT match GRUB_TIMEOUT_STYLE=
    if grep -qE '^[#[:space:]]*GRUB_TIMEOUT=' "$GRUB_FILE"; then
        sed -i -E 's|^[#[:space:]]*GRUB_TIMEOUT=.*|GRUB_TIMEOUT=0|' "$GRUB_FILE"
    else
        printf 'GRUB_TIMEOUT=0\n' >> "$GRUB_FILE"
    fi
    echo "    ${GRUB_FILE} patched (backup created). Updating GRUB..."
    if command -v update-grub >/dev/null 2>&1; then
        update-grub || echo "    WARN: update-grub failed"
    elif command -v grub-mkconfig >/dev/null 2>&1; then
        grub-mkconfig -o /boot/grub/grub.cfg || echo "    WARN: grub-mkconfig failed"
    else
        echo "    WARN: neither update-grub nor grub-mkconfig found - please run it by hand."
    fi
    echo "    GRUB: fast boot active (the menu is still reachable by holding SHIFT/ESC)."
else
    echo ">>> GRUB: skipped (boot menu unchanged)."
fi

# --- UR kinematics calibration: NOT here ------------------------------------
# It is tools/ur-calibrate.sh: it installs packages matching the ur_client_library ABI on a pinned UR stack and needs
# a powered arm, a measurement and not an installation step; here `-y` would answer its apt question unseen.

# --- build tools (as the real user, not root) -------------------------------
# One colcon workspace: rg6_description, rg6_control, gripper_control and tool_description (the macros the extras'
# tool files include).  The boot and gripper services run root-owned copies of its files (see rg6_tool_src).
DO_TOOLS=1
if [ -d "${TOOLS_WS}/install" ]; then
    confirm ">>> tools is built in ${TOOLS_WS}. Rebuild?" || DO_TOOLS=0
fi
if [ "$DO_TOOLS" -eq 1 ]; then
    echo ">>> Building ${TOOLS_WS} (colcon, user ${REAL_USER})"
    sudo -u "$REAL_USER" env HOME="$USER_HOME" bash -lc \
        "source '$ROS_SETUP' && cd '$TOOLS_WS' && colcon build" \
        || echo "    WARN: colcon build failed - without rg6_description and tool_description the gripper is missing" \
                "from the URDF, without rg6_control the joint-states relay."
else
    echo ">>> tools: skipped (the existing build stays)."
fi

# --- build husky (as the real user, not root) -------------------------------
# Both lidars' macros are built, so switching the model in robot.yaml needs no build; the lidar block builds the Qb2
# driver in src/.  After tools: the extras' tool files include tool_description's macros.
DO_HUSKY=1
if [ -d "${HUSKY_WS}/install" ]; then
    confirm ">>> husky is built in ${HUSKY_WS}. Rebuild?" || DO_HUSKY=0
fi
if [ "$DO_HUSKY" -eq 1 ]; then
    echo ">>> Building ${HUSKY_WS} (colcon, user ${REAL_USER})"
    sudo -u "$REAL_USER" env HOME="$USER_HOME" bash -lc \
        "source '$ROS_SETUP' && cd '$HUSKY_WS' && colcon build --packages-select husky_extras_description \
         husky_bringup husky_launch husky_bt_joy rs16_description qb2_description husky_lidar husky_navigation \
         husky_ur_state husky_manipulator_diagnostics husky_octomap_feed" \
        || echo "    WARN: colcon build failed - package://husky_extras_description stays unresolvable (arch without a" \
                "mesh), and clearpath-platform-extras finds no husky_bringup (no lidar)."
else
    echo ">>> husky: skipped (the existing build stays)."
fi

# --- install the patchers as root-owned copies -------------------------------
# The boot service runs them as root, so none may run from where a user can edit it (through git pull even the
# remote repo); a root-owned copy changes only with another installer run.

# Whether one file parses as python3.  Shared by install_repo_tool and the rg6_moveit_patch block below: the
# check guards WHAT is installed (Python run as root at boot), not where it comes from.
python_compiles() {
    python3 -c "import sys; compile(open(sys.argv[1]).read(), sys.argv[1], 'exec')" "$1"
}

RG6_PATCH_SRC="$(rg6_tool_src rg6_moveit_patch)"
if [ -n "$RG6_PATCH_SRC" ] && ! python_compiles "$RG6_PATCH_SRC"; then
    # DISCARDED like a broken checkout in install_repo_tool: a broken workspace should be noticed at install
    # time, not at the next boot as "MoveIt without the gripper".
    echo "    WARN: ${RG6_PATCH_SRC} is not valid Python - discarding it."
    RG6_PATCH_SRC=""
fi
if [ -n "$RG6_PATCH_SRC" ]; then
    echo ">>> Installing ${RG6_MOVEIT_PATCH_BIN} (copy of ${RG6_PATCH_SRC})"
    install -m 0755 -o root -g root "$RG6_PATCH_SRC" "$RG6_MOVEIT_PATCH_BIN"
    if RG6_MODEL_CONFIG_SRC="$(rg6_tool_src rg6_v2.yaml)" && [ -n "$RG6_MODEL_CONFIG_SRC" ]; then
        install -m 0644 -o root -g root "$RG6_MODEL_CONFIG_SRC" "$RG6_MODEL_CONFIG_DST"
        echo "    model config ─▶ ${RG6_MODEL_CONFIG_DST}  (from ${RG6_MODEL_CONFIG_SRC})"
    else
        echo "    WARN: rg6_v2.yaml not found - the patch falls back to its built-in 'open' angle at boot."
    fi
elif [ -f "$RG6_MOVEIT_PATCH_BIN" ]; then
    echo ">>> rg6_moveit_patch: no usable workspace tool - the existing copy ${RG6_MOVEIT_PATCH_BIN} stays."
else
    echo "    WARN: rg6_moveit_patch not found (is ${RG6_WS} built?) - it is inactive at boot until the installer runs again with the workspace present."
fi

# Every script of THIS repo under /usr/local/bin takes this route.  repo_file, not require_repo_file: a missing tool
# is a warning whose cost each caller owns, and a broken file in the checkout is discarded, not replaced from main.
# The arguments after rel and dst are a smoke test; returns 0 while a usable copy sits at dst, for callers to gate on.
install_repo_tool() {
    local rel="$1" dst="$2" src="" cand
    shift 2
    if cand="$(repo_file "$rel")"; then
        if python_compiles "$cand"; then
            src="$cand"
        else
            echo "    WARN: $cand is not valid Python - discarding it."
        fi
    else
        echo "    WARN: ${rel} found neither in the checkout nor under ${SETUP_WS} nor on GitHub."
    fi
    if [ -n "$src" ]; then
        echo ">>> Installing ${dst} (copy of ${src})"
        install -m 0755 -o root -g root "$src" "$dst"
        # "$@" would abort under bash 3.2's set -u when no smoke command was passed.
        if [ "$#" -gt 0 ]; then
            "$@" >/dev/null \
                || echo "    WARN: ${dst} smoke test failed - installed anyway (check the logs)."
        fi
    elif [ -f "$dst" ]; then
        echo ">>> ${rel}: no usable source - the existing copy ${dst} stays."
    fi
    [ -f "$dst" ]
}

# '|| true': a missing patcher degrades that one patch at boot (see above), it must not kill the installer.
install_repo_tool scripts/patch_realsense.py "$REALSENSE_PATCH_BIN" \
    "$REALSENSE_PATCH_BIN" --dry-run || true
install_repo_tool scripts/patch_physics.py "$PHYSICS_PATCH_BIN" \
    "$PHYSICS_PATCH_BIN" --dry-run || true
install_repo_tool scripts/patch_ride_height.py "$RIDE_HEIGHT_PATCH_BIN" \
    "$RIDE_HEIGHT_PATCH_BIN" --dry-run || true
install_repo_tool scripts/patch_platform_visuals.py "$PLATFORM_VISUALS_PATCH_BIN" \
    "$PLATFORM_VISUALS_PATCH_BIN" --dry-run || true
# An old copy goes only when nothing can still need it: the installed boot script (kept when its update is declined,
# or fetched from a branch that still calls the old name) calls it by name, and a replacement may have failed above.
replacements_installed=1
for bin in "$REALSENSE_PATCH_BIN" "$PHYSICS_PATCH_BIN" "$PLATFORM_VISUALS_PATCH_BIN"; do
    [ -f "$bin" ] || replacements_installed=0
done
for retired in $RETIRED_PATCH_BINS; do
    [ -f "$retired" ] || continue
    if [ "$replacements_installed" -eq 1 ] && ! grep -qF "$(basename "$retired")" "$PY_PATH" 2>/dev/null; then
        echo ">>> Removing ${retired}: the boot service calls the patcher under its current name"
        rm -f "$retired"
    else
        echo "    WARN: ${retired} stays: the installed boot script still calls it, or its replacement is missing."
    fi
done

# --- UR dashboard_client as a boot service (optional) ----------------------
# Clearpath's headless setup does not start it.  __node:=dashboard_client pins its services under
# ${MANIP_NS}/dashboard_client/*, where the ur_state_manager node expects them by default.
DO_DASH=1
if [ -f "$UR_DASH_UNIT_PATH" ]; then
    confirm ">>> ${UR_DASH_UNIT} is already installed. Update?" || DO_DASH=0
else
    confirm ">>> Install the UR dashboard_client as a boot service (power_on/brake_release/unlock/restart_safety)?" || DO_DASH=0
fi
if [ "$DO_DASH" -eq 1 ]; then
    echo ">>> Installing ${UR_DASH_WRAPPER} + ${UR_DASH_UNIT}"
    install_template systemd/ur-dashboard.sh.in "$UR_DASH_WRAPPER" 0755

    install_template systemd/clearpath-custom-ur-dashboard.service.in "$UR_DASH_UNIT_PATH" 0644
else
    echo ">>> UR dashboard_client: skipped."
fi

# --- build ur-state + boot service (optional) -------------------------------
# Built with the husky workspace above.  The dashboard_client runs in its own unit, so the launch gets
# start_dashboard_client:=false.
DO_USM=1
if [ -f "$USM_UNIT_PATH" ]; then
    confirm ">>> ${USM_UNIT} is already installed. Update the service?" || DO_USM=0
else
    confirm ">>> Install ur-state-manager (prepare/recover services; boot service)?" || DO_USM=0
fi
if [ "$DO_USM" -eq 1 ]; then
    echo ">>> Installing ${USM_WRAPPER} + ${USM_UNIT}"
    install_template systemd/ur-state-manager.sh.in "$USM_WRAPPER" 0755

    install_template systemd/clearpath-custom-ur-state-manager.service.in "$USM_UNIT_PATH" 0644
else
    echo ">>> ur-state-manager: skipped."
fi

# --- arm controllers: no service of their own ------------------------------
# The extra controllers come from husky_ur_state.launch.py (load_arm_controllers), and ur_state_manager switches them:
# same package, workspace, user and lifecycle as ur-state-manager, so no second unit.

# --- manipulators watchdog: driver reconnect on late power-up --------------
# auto_recover cannot cover a driver that failed once: it needs that driver's connection for its own inputs.  The
# wrapper runs as root (systemctl restart), the ROS check as ${REAL_USER} (same ROS graph).
DO_WD=1
if [ -f "$WD_UNIT_PATH" ]; then
    confirm ">>> manipulators-watchdog is already installed. Update?" || DO_WD=0
else
    confirm ">>> Install manipulators-watchdog (driver restart when the arm is powered up late)?" || DO_WD=0
fi
if [ "$DO_WD" -eq 1 ]; then
    echo ">>> Installing ${WD_BIN} + ${WD_UNIT} + ${WD_TIMER}"
    # A FILE in this repo, like the patcher, so shellcheck, `bash -n` and editors see it.  require_repo_file: the
    # timer without its wrapper is a unit that fails every ten seconds.
    WD_SRC="$(require_repo_file scripts/manipulators_watchdog.sh)"
    bash -n "$WD_SRC" \
        || { echo "ERROR: $WD_SRC is not valid bash - refusing to deploy the watchdog." >&2; exit 1; }
    install -m 0755 -o root -g root "$WD_SRC" "$WD_BIN"

    install_template systemd/clearpath-custom-manipulators-watchdog.service.in "$WD_UNIT_PATH" 0644

    install_template systemd/clearpath-custom-manipulators-watchdog.timer.in "$WD_TIMER_PATH" 0644

    # --- SIGINT stop drop-in for clearpath-manipulators.service -------------
    # On SIGINT the ROS nodes shut down cleanly and close the reverse socket, instead of ignoring SIGTERM for 90 s and
    # holding it against the next HW activation.  It layers over Clearpath's unit and survives package updates.
    install -d -m 0755 "$WD_MANIP_DROPIN_DIR"
    install_template systemd/clearpath-manipulators.service.d/override.conf.in "$WD_MANIP_DROPIN" 0644
else
    echo ">>> manipulators-watchdog: skipped."
fi

# --- joint-states relay -------------------------------------------
# gripper_control's joint_state_relay puts the arm's and the gripper's joint_states on platform/joint_states RELIABLE,
# as move_group subscribes (not topic_tools: best-effort; see joint_state_relay.cpp).  Needs move_arm_joint_states.
echo ">>> Installing ${JS_WRAPPER} + ${JS_UNIT}"
install_template systemd/joint-states.sh.in "$JS_WRAPPER" 0755

install_template systemd/clearpath-custom-joint-states.service.in "$JS_UNIT_PATH" 0644

# --- octomap feed: the dense obstacle layer for move_group -----------------
# robot.yaml's platform.extras.launch starts the feed and sets move_group's sensor parameters.  Only a CHECK here: no
# apt for moveit_ros_perception (the PointCloudOctomapUpdater); installing it is an admin decision.
if ! ls -d /opt/ros/*/share/moveit_ros_perception >/dev/null 2>&1; then
    echo "    WARN: ros-<distro>-moveit-ros-perception is NOT installed."
    echo "          The octomap stays inactive until the package is there."
    echo "          Install it ONLY deliberately, in a maintenance window (mind the"
    echo "          apt history of this robot; check with 'apt-get install -s' first)."
fi
if [ -f "$RETIRED_OCTO_UNIT_PATH" ]; then
    echo ">>> Removing ${RETIRED_OCTO_UNIT}: robot.yaml's platform.extras.launch starts the feed"
    systemctl disable --now "$RETIRED_OCTO_UNIT" || true
    rm -f "$RETIRED_OCTO_UNIT_PATH" "$RETIRED_OCTO_WRAPPER" "$RETIRED_OCTO_BIN"
    systemctl daemon-reload
fi

# --- lidar (optional) --------------------------------------------------------
# robot.yaml's platform.extras.launch starts the chain in clearpath-platform-extras (husky_bringup's lidar.launch.py),
# which finds the husky workspace through /etc/clearpath/setup.bash.  What that service cannot bring along is here:
#   - rslidar_sdk and pointcloud_to_laserscan from apt, only while a simulation shows nothing but new packages (the
#     pinned ROS snapshot).  Without them the extras launch dies at its start.
#   - the self filter (C++) builds against geometric_shapes, from apt as well; the colcon build below needs it.
LIDAR_APT=(ros-jazzy-rslidar-sdk ros-jazzy-pointcloud-to-laserscan ros-jazzy-geometric-shapes)
# The Qb2's driver, built from its tag only where robot.yaml names the Qb2: Blickfeld ships no apt package and claims
# Foxy and Humble, not Jazzy, so a failed build only warns (R88).  Its CMake fetches Blickfeld's protocol from GitHub,
# so this needs the network; QB2_APT holds its README's build dependencies.
QB2_DRIVER_URL="https://github.com/Blickfeld/blickfeld_qb2_ros2_driver.git"
QB2_DRIVER_TAG="v2.1.0"
QB2_DRIVER_DIR="${HUSKY_WS}/src/blickfeld_qb2_ros2_driver"   # untracked (husky's .gitignore)
QB2_APT=(libgrpc++-dev protobuf-compiler-grpc libprotobuf-dev ros-jazzy-diagnostic-updater)
# apt-get install of "$@", but only while a simulation shows nothing but new packages.
apt_add_only() {
    local sim
    echo ">>> apt: $* (simulated first)"
    sim="$(apt-get -s install "$@" 2>/dev/null || true)"
    if grep -qE '^Remv |^Inst [^ ]+ \[|DOWNGRADED' <<<"$sim"; then
        echo "    WARN: apt would remove, downgrade or upgrade an installed package - nothing installed:"
        grep -E '^(Remv|Inst) ' <<<"$sim" | sed 's/^/          /'
        return 1
    fi
    DEBIAN_FRONTEND=noninteractive apt-get install -y --no-upgrade "$@" \
        || { echo "    WARN: apt-get install failed."; return 1; }
}
lidar_missing() {
    local pkg missing=""
    for pkg in rslidar_sdk pointcloud_to_laserscan geometric_shapes; do
        ls -d /opt/ros/*/share/"$pkg" >/dev/null 2>&1 || missing="${missing} ${pkg}"
    done
    printf '%s' "$missing"
}
DO_LIDAR=1
if [ -z "$(lidar_missing)" ]; then
    confirm ">>> The lidar's packages are installed. Check the Qb2 driver against robot.yaml again?" || DO_LIDAR=0
else
    confirm ">>> Install the lidar (apt: ${LIDAR_APT[*]})?" || DO_LIDAR=0
fi
if [ "$DO_LIDAR" -eq 1 ]; then
    [ -n "$(lidar_missing)" ] && { apt_add_only "${LIDAR_APT[@]}" || true; }
    LIDAR_MISSING="$(lidar_missing)"
    [ -n "$LIDAR_MISSING" ] && \
        echo "    WARN: not installed:${LIDAR_MISSING} - clearpath-platform-extras cannot start the lidar."
    # The self filter builds against geometric_shapes, which arrives only here, after the husky build above: a first
    # run builds husky_lidar, and what depends on it, once more.
    if [ ! -x "${HUSKY_WS}/install/husky_lidar/lib/husky_lidar/self_filter" ] \
        && ls -d /opt/ros/*/share/geometric_shapes >/dev/null 2>&1; then
        echo ">>> Building husky_lidar and its dependents in ${HUSKY_WS} (colcon, user ${REAL_USER})"
        sudo -u "$REAL_USER" env HOME="$USER_HOME" bash -lc \
            "source '$ROS_SETUP' && cd '$HUSKY_WS' && colcon build --packages-above husky_lidar" \
            || echo "    WARN: husky_lidar did not build - the lidar runs without its self filter."
    fi
    # These .pth files put a source tree's husky_lidar on the system Python's path: left in place, they would put a
    # second husky_lidar beside the workspace's.
    rm -f "$(python3 -c 'import site; print(site.getsitepackages()[0])')"/clair-{onboard,husky}.pth
    # Read through husky_lidar itself, from its source tree: the one place robot.yaml is parsed.
    _read_model='import sys; from husky_lidar import models; print(models.robot_model(sys.argv[1]).name)'
    LIDAR_MODEL="$(PYTHONPATH="${HUSKY_WS}/src/husky_lidar" python3 -c "$_read_model" "${SETUP_WS}/config/robot.yaml" \
        2>/dev/null || true)"
    echo ">>> robot.yaml's lidar: ${LIDAR_MODEL:-unreadable}"
    if [ "$LIDAR_MODEL" = "qb2" ]; then
        apt_add_only "${QB2_APT[@]}" || true
        if [ ! -d "$QB2_DRIVER_DIR/.git" ]; then
            sudo -u "$REAL_USER" git clone --quiet --depth 1 --branch "$QB2_DRIVER_TAG" \
                "$QB2_DRIVER_URL" "$QB2_DRIVER_DIR" || echo "    WARN: cloning ${QB2_DRIVER_URL} failed."
        elif [ "$(sudo -u "$REAL_USER" git -C "$QB2_DRIVER_DIR" describe --tags 2>/dev/null)" != "$QB2_DRIVER_TAG" ]
        then
            echo "    WARN: ${QB2_DRIVER_DIR} is not at ${QB2_DRIVER_TAG} - left as it is, built as it is."
        fi
        if [ -d "$QB2_DRIVER_DIR" ]; then
            echo ">>> Building blickfeld_qb2_ros2_driver ${QB2_DRIVER_TAG} in ${HUSKY_WS} (colcon, user ${REAL_USER})"
            sudo -u "$REAL_USER" env HOME="$USER_HOME" bash -lc \
                "source '$ROS_SETUP' && cd '$HUSKY_WS' && colcon build --packages-select blickfeld_qb2_ros2_driver" \
                || echo "    WARN: the Qb2 driver did not build (Blickfeld claims Foxy and Humble, not Jazzy; R88)" \
                        "- clearpath-platform-extras cannot start the lidar."
        fi
    fi
else
    echo ">>> lidar: skipped."
fi
if [ -f "$RETIRED_LIDAR_UNIT_PATH" ]; then
    echo ">>> Removing ${RETIRED_LIDAR_UNIT}: robot.yaml's platform.extras.launch starts the lidar"
    systemctl disable --now "$RETIRED_LIDAR_UNIT" || true
    rm -f "$RETIRED_LIDAR_UNIT_PATH" "$RETIRED_LIDAR_WRAPPER"
    systemctl daemon-reload
fi
echo ">>> Installing ${EXTRAS_DROPIN} (stop of clearpath-platform-extras)"
install -d -m 0755 "$EXTRAS_DROPIN_DIR"
install_template systemd/clearpath-platform-extras.service.d/override.conf.in "$EXTRAS_DROPIN" 0644
echo ">>> Installing ${PLATFORM_DROPIN} (stop bound for clearpath-platform)"
install -d -m 0755 "$PLATFORM_DROPIN_DIR"
install_template systemd/clearpath-platform.service.d/override.conf.in "$PLATFORM_DROPIN" 0644

# --- Nav2 on the robot (optional) -------------------------------------------
# On the robot Nav2 reads its sensors locally: offboard over the LAN, scans arrived 64 ms late and slam_toolbox dropped
# them.  Packages as in the plant-mock image, parameters and launch from husky_navigation, so both run the same Nav2.
DO_NAV=1
if [ -f "$NAV_UNIT_PATH" ]; then
    confirm ">>> ${NAV_UNIT} is already installed. Update it?" || DO_NAV=0
else
    confirm ">>> Install Nav2 on the robot (apt: ${#NAV_APT[@]} packages and their dependencies; started on demand)?" \
        || DO_NAV=0
fi
if [ "$DO_NAV" -eq 1 ]; then
    if ls -d /opt/ros/*/share/nav2_bringup >/dev/null 2>&1 || apt_add_only "${NAV_APT[@]}"; then
        echo ">>> Installing ${NAV_WRAPPER} + ${NAV_UNIT} + ${NAV_SUDOERS_PATH}"
        install_template systemd/navigation.sh.in "$NAV_WRAPPER" 0755
        install_template systemd/clearpath-custom-navigation@.service.in "$NAV_UNIT_PATH" 0644
        # visudo first: a broken drop-in under /etc/sudoers.d takes every sudo on the robot with it.
        install_template systemd/clearpath-custom-navigation.sudoers.in "${NAV_SUDOERS_PATH}.new" 0440
        if visudo -cf "${NAV_SUDOERS_PATH}.new" >/dev/null; then
            mv "${NAV_SUDOERS_PATH}.new" "$NAV_SUDOERS_PATH"
        else
            rm -f "${NAV_SUDOERS_PATH}.new"
            echo "    WARN: the sudoers drop-in did not validate -- starting Nav2 needs a password."
        fi
        systemctl daemon-reload
    else
        echo "    WARN: Nav2's packages are missing -- the unit is not installed."
    fi
else
    echo ">>> Nav2 on the robot: skipped."
fi

# --- manipulator diagnostics (optional) ------------------------------------
# robot.yaml's analyzer for it is unconditional: without this node Cockpit shows the group as STALE.  Uninstall:
# 'systemctl disable --now clearpath-custom-manipulator-diagnostics', delete the unit file, reboot.
DO_MD=1
if [ -f "$MD_UNIT_PATH" ]; then
    confirm ">>> ${MD_UNIT} is already installed. Update?" || DO_MD=0
else
    confirm ">>> Install the manipulator diagnostics (UR5 + RG6 then appear in Cockpit/diagnostics_agg)?" || DO_MD=0
fi
if [ "$DO_MD" -eq 1 ]; then
    # The node comes from husky_manipulator_diagnostics in the husky build above; the unit only starts it.
    echo ">>> Installing ${MD_WRAPPER} + ${MD_UNIT}"
    install_template systemd/manipulator-diagnostics.sh.in "$MD_WRAPPER" 0755
    install_template systemd/clearpath-custom-manipulator-diagnostics.service.in "$MD_UNIT_PATH" 0644
else
    echo ">>> Manipulator diagnostics: skipped."
fi
if [ -f "$RETIRED_MD_BIN" ]; then
    echo ">>> Removing ${RETIRED_MD_BIN}: husky_manipulator_diagnostics carries the node now"
    rm -f "$RETIRED_MD_BIN"
fi

# --- ds4drv masked (optional) ------------------------------------------------
# This robot drives with the Xbox pad (udev input/xbox_pad); ds4drv's virtual PS4 pad takes js0, and masked holds where
# a disable does not.  Undo: 'sudo systemctl unmask ds4drv && sudo systemctl enable --now ds4drv'.
if systemctl list-unit-files ds4drv.service >/dev/null 2>&1 \
        && [ "$(systemctl is-enabled ds4drv.service 2>/dev/null || true)" != "masked" ]; then
    if confirm ">>> Mask ds4drv (PS4 pad driver; this robot drives with the Xbox pad)?"; then
        systemctl disable --now ds4drv.service || true
        systemctl mask ds4drv.service
        echo "    ds4drv stopped and masked."
    else
        echo ">>> ds4drv: left as it is."
    fi
fi

# --- Bluetooth joystick pairing (optional) ----------------------------------
# husky_bt_joy is the BlueZ agent the robot lacks (pairing only in the bt_joy/open_pairing window, HID only); it starts
# only where the D-Bus policy written here lets the robot user talk to org.bluez.  Uninstalling: delete the policy.
DO_BT_JOY=1
if [ -f "$BT_JOY_DBUS_POLICY" ]; then
    confirm ">>> ${BT_JOY_DBUS_POLICY} is already installed. Update?" || DO_BT_JOY=0
else
    confirm ">>> Install the Bluetooth joystick pairing (Echo for Android pairs as the robot's gamepad)?" || DO_BT_JOY=0
fi
if [ "$DO_BT_JOY" -eq 1 ]; then
    echo ">>> Installing ${BT_JOY_DBUS_POLICY}"
    # bluez's own policy lets only root (and on Ubuntu the bluetooth group) send to org.bluez; bluetoothd's calls
    # back into the agent are covered by that same file's root policy.
    cat > "$BT_JOY_DBUS_POLICY" <<EOF
<!DOCTYPE busconfig PUBLIC "-//freedesktop//DTD D-BUS Bus Configuration 1.0//EN"
 "http://www.freedesktop.org/standards/dbus/1.0/busconfig.dtd">
<!-- husky_bt_joy: the pairing agent runs as ${REAL_USER}. -->
<busconfig>
  <policy user="${REAL_USER}">
    <allow send_destination="org.bluez"/>
  </policy>
</busconfig>
EOF
    chmod 0644 "$BT_JOY_DBUS_POLICY"
    systemctl reload dbus || echo "    WARN: 'systemctl reload dbus' failed - the policy takes effect at the next boot."
else
    echo ">>> Bluetooth joystick pairing: skipped."
fi
if [ -f "$RETIRED_BT_JOY_BIN" ]; then
    echo ">>> Removing ${RETIRED_BT_JOY_BIN}: husky_bt_joy carries the agent now"
    rm -f "$RETIRED_BT_JOY_BIN"
fi
if [ -f "$RETIRED_BT_JOY_UNIT_PATH" ]; then
    echo ">>> Removing ${RETIRED_BT_JOY_UNIT}: robot.yaml's platform.extras.launch starts the pairing"
    systemctl disable --now "$RETIRED_BT_JOY_UNIT" || true
    rm -f "$RETIRED_BT_JOY_UNIT_PATH" "$RETIRED_BT_JOY_WRAPPER"
    systemctl daemon-reload
fi

# --- the arm's files: kinematics calibration and RTDE recipe ----------------
# Read from the checkout, not copied.  Without the calibration the UR xacro cannot expand; without the recipe (no tool
# DO) the driver dies at RTDE setup beside the OnRobot URCap, which holds tool_digital_output_mask.
while IFS= read -r _arm_file; do
    [ -f "$_arm_file" ] || echo "    WARN: ${_arm_file} (robot.yaml names it) missing - the UR driver does NOT start."
done < <(arm_files "$ROBOT_YAML_SRC")

# --- RG6 gripper bridge (XML-RPC to the OnRobot URCap) --------------------
# With the tool DO taken out, this node commands the gripper over XML-RPC (rg_grip on 192.168.131.40:41414).  Onboard:
# the workstation has no route to the arm subnet, and the robot must grip without the radio link too.
RG6_KIN_DST="${BIN_DIR}/rg6_finger_kinematics.json"

DO_RG6_BRIDGE=1
if [ -f "$RG6_BRIDGE_UNIT_PATH" ]; then
    confirm ">>> ${RG6_BRIDGE_UNIT} is already installed. Update?" || DO_RG6_BRIDGE=0
else
    confirm ">>> Install the RG6 gripper bridge (commands the gripper over XML-RPC to the OnRobot URCap)?" || DO_RG6_BRIDGE=0
fi

if [ "$DO_RG6_BRIDGE" -eq 1 ]; then
    # From the gripper workspace, not from setup/: the bridge is the DRIVER half of the gripper, whose mock
    # half (gripper_control's gripper_sim) lies beside it -- same action, same bridge_state fields, same linkage
    # table.  What belongs here is what surrounds it: this unit, its wrapper, and the root-owned copy below.
    if ! RG6_SRC="$(rg6_tool_src rg6_grip_bridge.py)" || [ -z "$RG6_SRC" ]; then
        echo "    WARN: rg6_grip_bridge.py not found in ${RG6_WS} (cloned and built?) -"
        echo "          RG6 bridge skipped."
        DO_RG6_BRIDGE=0
        RG6_SRC=""
    elif ! python3 -c "import sys; compile(open(sys.argv[1]).read(), sys.argv[1], 'exec')" "$RG6_SRC"; then
        echo "    WARN: ${RG6_SRC} is not valid Python - discarding it."
        DO_RG6_BRIDGE=0
    fi
fi

if [ "$DO_RG6_BRIDGE" -eq 1 ]; then
    # The linkage table (joint angle -> grip width), generated from the generated URDF by
    # rg6/tools/derive_finger_kinematics.py; robot_contract is private and not clonable from the robot.  Without it the
    # node can neither publish the finger joint nor turn a goal into a width; it resolves the table beside itself.
    if RG6_KIN_SRC="$(rg6_tool_src rg6_finger_kinematics.json)" && [ -n "$RG6_KIN_SRC" ]; then
        install -m 0644 -o root -g root "$RG6_KIN_SRC" "$RG6_KIN_DST"
        echo "    linkage table ─▶ ${RG6_KIN_DST}  (from ${RG6_KIN_SRC})"
    else
        echo "    WARN: rg6_finger_kinematics.json missing - the node does NOT start without it."
        DO_RG6_BRIDGE=0
    fi
fi

if [ "$DO_RG6_BRIDGE" -eq 1 ]; then
    echo ">>> Installing ${RG6_BRIDGE_BIN}"
    install -m 0755 -o root -g root "$RG6_SRC" "$RG6_BRIDGE_BIN"
    # Selftest without ROS -- units, float coercion, clamping, timeout, the wire
    # contract, the linkage, concurrency.
    python3 "$RG6_BRIDGE_BIN" --selftest \
        || echo "    WARN: selftest failed - the service is installed anyway (check the logs)."

    install_template systemd/rg6-grip-bridge-wrapper.in "$RG6_BRIDGE_WRAPPER" 0755

    install_template systemd/clearpath-custom-rg6-grip-bridge.service.in "$RG6_BRIDGE_UNIT_PATH" 0644
    systemctl daemon-reload
    systemctl enable "$RG6_BRIDGE_UNIT" >/dev/null 2>&1 \
        || echo "    WARN: systemctl enable ${RG6_BRIDGE_UNIT} failed."
    echo ">>> ${RG6_BRIDGE_UNIT} installed and enabled."
else
    echo ">>> RG6 gripper bridge: skipped."
fi

# --- Cockpit plugin with the manipulator panel (optional) -------------------
# Its manipulator view reads diagnostics_agg, so without the manipulator-diagnostics service it stays invisible.  It
# shadows the apt package (see CKPT_PKG_DIR), whose updates then show no effect: update the fork instead.
DO_CKPT=1
if [ -d "$CKPT_PKG_DIR" ]; then
    confirm ">>> The Cockpit plugin (fork with the manipulator panel) is installed. Update?" || DO_CKPT=0
else
    confirm ">>> Install the Cockpit plugin with the manipulator panel (shadows the apt plugin under /usr/share)?" || DO_CKPT=0
fi
if [ "$DO_CKPT" -eq 1 ]; then
    if ! dpkg -s cockpit-bridge >/dev/null 2>&1; then
        echo "    WARN: cockpit-bridge is not installed - the plugin only becomes visible after Cockpit is installed."
    fi
    CKPT_OK=1
    if [ ! -d "$CKPT_WS" ]; then
        echo "    WARN: ${CKPT_WS} is missing (husky not cloned?)."
        CKPT_OK=0
    fi
    if [ "$CKPT_OK" -eq 1 ]; then
        # Prefers a prebuilt dist/: the build needs nodejs, npm and a git fetch of the Cockpit library, which do not
        # belong on the robot, so this installs no nodejs and builds only where the toolchain already is.
        if [ ! -f "${CKPT_WS}/dist/manifest.json" ]; then
            if command -v npm >/dev/null 2>&1 && command -v make >/dev/null 2>&1; then
                echo ">>> No prebuilt dist/ - building on the robot (npm + make)"
                sudo -u "$REAL_USER" env HOME="$USER_HOME" bash -lc \
                    "cd '$CKPT_WS' && npm ci --ignore-scripts && make" || CKPT_OK=0
            else
                echo "    WARN: neither dist/ nor npm/make present."
                echo "          Build it on a machine WITH the toolchain and bring the result over:"
                echo "            git clone ${HUSKY_REPO_URL} && cd husky/cockpit-diagnostics && npm ci --ignore-scripts && make"
                echo "            rsync -a dist/ ${REAL_USER}@<robot>:${CKPT_WS}/dist/"
                echo "          Then run this installer again."
                CKPT_OK=0
            fi
        fi
    fi
    if [ "$CKPT_OK" -eq 1 ] && [ -f "${CKPT_WS}/dist/manifest.json" ]; then
        echo ">>> Installing the plugin to ${CKPT_PKG_DIR}"
        # Remove the old content so that deleted files do not linger.
        rm -rf "$CKPT_PKG_DIR"
        install -d -m 0755 "$CKPT_PKG_DIR"
        cp -r "${CKPT_WS}/dist/." "$CKPT_PKG_DIR/"
        chown -R root:root "$CKPT_PKG_DIR"
        # Source maps are large and useless on the robot (the Debian package
        # throws them away too).
        find "$CKPT_PKG_DIR" -name '*.map' -delete
        echo "    Reload Cockpit: a browser reload on http://<robot>:9090 is enough."
    else
        echo "    WARN: Cockpit plugin not installed (see the messages above) - the apt plugin stays active."
    fi
else
    echo ">>> Cockpit plugin: skipped."
fi

# --- Cockpit page "Roboter-Werkzeuge" (optional) ---------------------------
# Static files, so installed straight out of the checkout.  The copy is the package's OWN install.sh: its FILES=(...)
# decides what belongs in the package and --verify reads the same list, so no copy of it here can drift (R28).
DO_CRT=1
if [ -d "$CRT_PKG_DIR" ]; then
    confirm ">>> The Cockpit page \"Roboter-Werkzeuge\" is installed. Update?" || DO_CRT=0
else
    confirm ">>> Install the Cockpit page \"Roboter-Werkzeuge\" (offboard-lite container + VNC)?" || DO_CRT=0
fi
if [ "$DO_CRT" -eq 1 ]; then
    if ! dpkg -s cockpit-bridge >/dev/null 2>&1; then
        echo "    WARN: cockpit-bridge is not installed - the page only becomes visible after Cockpit is installed."
    fi
    CRT_OK=1
    if [ ! -f "${CRT_WS}/install.sh" ]; then
        echo "    WARN: ${CRT_WS}/install.sh is missing - page not installed."
        CRT_OK=0
    fi
    if [ "$CRT_OK" -eq 1 ]; then
        # Runs as root (this installer re-execed itself), so install.sh does its
        # chown root:root branch -- under /usr/local the package must not belong
        # to the caller.
        if PREFIX="$CRT_PREFIX" bash "${CRT_WS}/install.sh"; then
            echo "    Reload Cockpit: a browser reload on http://<robot>:9090 is enough."
        else
            echo "    WARN: ${CRT_WS}/install.sh failed - page not installed."
        fi
    fi
else
    echo ">>> Cockpit page \"Roboter-Werkzeuge\": skipped."
fi

# --- robot.yaml symlink -- LAST before enabling, after every build ----------
# clearpath-robot-check md5sums /etc/clearpath/robot.yaml every second (through the symlink) and restarts the stack on
# a change: set before the builds, that restart finds no husky_bringup (R90).
echo ">>> robot.yaml: symlink (${ROBOT_YAML_SRC} ─▶ ${ROBOT_YAML_PATH})"
if [ -f "${ROBOT_YAML_SRC}" ]; then
    if [ -L "$ROBOT_YAML_PATH" ] && [ "$(readlink -f "$ROBOT_YAML_PATH")" = "$(readlink -f "${ROBOT_YAML_SRC}")" ]; then
        echo "    symlink already correct - no change."
    else
        # A dangling symlink is what a `git pull` leaves when the target moved, and the stack then sits without its
        # config: say so rather than heal it quietly, or nobody learns that a pull alone is not a roll-out.
        if [ -L "$ROBOT_YAML_PATH" ] && [ ! -e "$ROBOT_YAML_PATH" ]; then
            echo "    NOTE: ${ROBOT_YAML_PATH} pointed at $(readlink "$ROBOT_YAML_PATH"), which does not exist."
            echo "          A pull moved the file; re-pointing it at ${ROBOT_YAML_REL} now."
        fi
        # Back up an existing REAL file before the symlink replaces it -- unless it is this run's own frozen copy.
        if [ -f "$ROBOT_YAML_PATH" ] && [ ! -L "$ROBOT_YAML_PATH" ] && [ "$ROBOT_YAML_FROZEN" != 1 ]; then
            if ! cmp -s "$ROBOT_YAML_PATH" "${ROBOT_YAML_SRC}"; then
                echo "    ATTENTION: the existing ${ROBOT_YAML_PATH} differs from the repo state!"
                confirm "    Replace it with the symlink anyway (a backup is created)?" || {
                    echo "    robot.yaml: skipped (symlink NOT set)."; SKIP_SYMLINK=1; }
            fi
            [ "${SKIP_SYMLINK:-0}" = "1" ] || cp -a "$ROBOT_YAML_PATH" "${ROBOT_YAML_PATH}.pre-symlink.$(date +%Y%m%d%H%M%S)"
        fi
        if [ "${SKIP_SYMLINK:-0}" != "1" ]; then
            # Owned by the user the Clearpath generators run as (clearpath-robot.service: User=robot): owned by root,
            # the generator cannot write /etc/clearpath/package.xml and generate_semantic_description dies at boot.
            install -d -m 0755 -o "$REAL_USER" -g "$REAL_USER" "$(dirname "$ROBOT_YAML_PATH")"
            ln -sfn "${ROBOT_YAML_SRC}" "$ROBOT_YAML_PATH"
            echo "    symlink set: ${ROBOT_YAML_PATH} ─▶ ${ROBOT_YAML_SRC}"
        fi
    fi
else
    echo "    WARN: ${ROBOT_YAML_SRC} missing - symlink NOT set, the existing file stays."
fi

# --- enable ----------------------------------------------------------------
echo ">>> Reloading systemd + enabling the services (+ starting them, not only the boot symlink)"
systemctl daemon-reload
# enable --now: plain 'enable' starts the units only at the next boot, and until then the custom stack
# (ur-state-manager, the watchdog timer) stays dead.  Wants=clearpath-manipulators pulls the driver up; After= orders.
systemctl enable --now "$UNIT_NAME" "$JS_UNIT"
[ -f "$UR_DASH_UNIT_PATH" ] && systemctl enable --now "$UR_DASH_UNIT"
[ -f "$USM_UNIT_PATH" ] && systemctl enable --now "$USM_UNIT"
# Watchdog: enable + start the TIMER (the .service is the oneshot check it triggers).
[ -f "$WD_TIMER_PATH" ] && systemctl enable --now "$WD_TIMER"
[ -f "$MD_UNIT_PATH" ] && systemctl enable --now "$MD_UNIT"
# Start the bridge IMMEDIATELY too, not only on the next boot: without it
# rg6_finger_joint is missing from /joint_states, and until the reboot move_group
# plans against a hand in its default pose (R22 in the ROBOTER-TODO archive).
[ -f "$RG6_BRIDGE_UNIT_PATH" ] && systemctl enable --now "$RG6_BRIDGE_UNIT"

echo ">>> Checking the unit syntax"
VERIFY_UNITS=("$UNIT_PATH" "$JS_UNIT_PATH")
[ -f "$UR_DASH_UNIT_PATH" ] && VERIFY_UNITS+=("$UR_DASH_UNIT_PATH")
[ -f "$USM_UNIT_PATH" ] && VERIFY_UNITS+=("$USM_UNIT_PATH")
[ -f "$WD_UNIT_PATH" ] && VERIFY_UNITS+=("$WD_UNIT_PATH" "$WD_TIMER_PATH")
[ -f "$MD_UNIT_PATH" ] && VERIFY_UNITS+=("$MD_UNIT_PATH")
[ -f "$RG6_BRIDGE_UNIT_PATH" ] && VERIFY_UNITS+=("$RG6_BRIDGE_UNIT_PATH")
systemd-analyze verify "${VERIFY_UNITS[@]}" && echo "    units OK."

# --- apply the patches once now --------------------------------------------
# The guard is robot.yaml: it proves that /etc/clearpath is set up, whichever steps the patcher performs; each step
# guards against its own missing files.
if [ -f "$ROBOT_YAML_PATH" ]; then
    echo ">>> Applying the config patches once now"
    "$PY_PATH" || true
fi

echo
echo "=============================================================="
echo "Installation complete."
echo "  ${UNIT_NAME} : patches the configs on every boot"
echo "  ${ROBOT_YAML_PATH} ─▶ ${ROBOT_YAML_SRC} (symlink, SSOT in the repo)"
echo "  ${JS_UNIT}           : arm + gripper relay onto platform/joint_states"
echo "  ${SYSCTL_UR_PORTS} : UR driver ports 50001-50004 out of the ephemeral range"
[ -f "$UR_DASH_UNIT_PATH" ] && \
echo "  ${UR_DASH_UNIT}           : starts the ur_robot_driver dashboard_client"
[ -f "$USM_UNIT_PATH" ] && \
echo "  ${USM_UNIT}       : starts ur_state_manager (prepare/recover, controller modes) + extra controllers"
[ -f "$WD_TIMER_PATH" ] && \
echo "  ${WD_TIMER}    : driver reconnect on a late arm power-up OR a stuck reconnect after a service restart (health signal = JSC stream, cadence 10s)"
echo "  clearpath-manipulators.service.d/override.conf : SIGINT stop drop-in (clean driver shutdown, prevents the socket collision on reconnect)"
[ -f "$RG6_MOVEIT_PATCH_BIN" ] && \
echo "  ${RG6_MOVEIT_PATCH_BIN}     : root-owned copy of rg6_moveit_patch (used by the boot service, updated only by the installer)"
[ -f "$PHYSICS_PATCH_BIN" ] && \
echo "  ${PHYSICS_PATCH_BIN}        : root-owned copy of scripts/patch_physics.py (used by the boot service, updated only by the installer)"
[ -f "$REALSENSE_PATCH_BIN" ] && \
echo "  ${REALSENSE_PATCH_BIN}      : root-owned copy of scripts/patch_realsense.py (same; offboard too)"
[ -f "$RIDE_HEIGHT_PATCH_BIN" ] && \
echo "  ${RIDE_HEIGHT_PATCH_BIN}    : root-owned copy of scripts/patch_ride_height.py (same; offboard too)"
[ -f "$PLATFORM_VISUALS_PATCH_BIN" ] && \
echo "  ${PLATFORM_VISUALS_PATCH_BIN}: root-owned copy of scripts/patch_platform_visuals.py (same; offboard too)"
echo "  husky_octomap_feed : depth─▶PointCloud2 for MoveIt's octomap; clearpath-platform-extras starts it"
[ -z "$(lidar_missing)" ] && \
echo "  lidar apt packages : rslidar_sdk, pointcloud_to_laserscan, geometric_shapes for the self filter"
[ -f "$MD_UNIT_PATH" ] && \
echo "  ${MD_UNIT} : UR5 + RG6 ─▶ diagnostic_msgs (the analyzers come from robot.yaml)"
[ -f "$BT_JOY_DBUS_POLICY" ] && \
echo "  husky_bt_joy : BlueZ agent, Echo for Android pairs as the joystick; clearpath-platform-extras starts it"
[ -f "$RG6_BRIDGE_UNIT_PATH" ] && \
echo "  ${RG6_BRIDGE_UNIT} : RG6 over XML-RPC to the OnRobot URCap (grip commands, finger joint, gripper state)"
[ -d "$CKPT_PKG_DIR" ] && \
echo "  ${CKPT_PKG_DIR} : Cockpit plugin with the manipulator panel (shadows the apt plugin under /usr/share)"
echo
echo "For EVERYTHING to take effect, restart once:"
echo "  sudo systemctl restart clearpath-robot   # or reboot"
echo
echo "Logs:"
echo "  journalctl -t clearpath-custom-setup -b"
echo "  journalctl -u ${JS_UNIT} -b"
[ -f "$UR_DASH_UNIT_PATH" ] && \
echo "  journalctl -u ${UR_DASH_UNIT} -b"
[ -f "$USM_UNIT_PATH" ] && \
echo "  journalctl -u ${USM_UNIT} -b"
[ -f "$WD_TIMER_PATH" ] && \
echo "  journalctl -t manipulators-watchdog -b   # + 'systemctl list-timers ${WD_TIMER}'"
echo "  journalctl -u clearpath-platform-extras -b | grep octomap_feed   # + 'ros2 topic hz …/camera_0/octomap_points'"
[ -z "$(lidar_missing)" ] && \
echo "  journalctl -u clearpath-platform-extras -b   # + 'ros2 topic hz /${ROBOT_NS}/sensors/lidar3d_0/points'"
[ -f "$MD_UNIT_PATH" ] && \
echo "  journalctl -u ${MD_UNIT} -b   # + 'ros2 topic echo ${MANIP_NS%/manipulators}/diagnostics_agg'"
[ -f "$BT_JOY_DBUS_POLICY" ] && \
echo "  journalctl -u clearpath-platform-extras -b | grep bt_joy   # + 'bluetoothctl devices Paired'"
[ -f "$RG6_BRIDGE_UNIT_PATH" ] && \
echo "  journalctl -u ${RG6_BRIDGE_UNIT} -b   # + 'ros2 topic echo ${MANIP_NS}/rg6/bridge_state'"
echo
echo "Note: robot.yaml is managed from the git repo (SSOT)."
echo "  Maintain changes (platform.extras.urdf, system.ros2.workspaces, arm/sensor config)"
echo "  in the repo (${SETUP_WS}) - the symlink makes them effective IMMEDIATELY:"
echo "  clearpath-robot-check detects the change and restarts the stack."
echo "=============================================================="
