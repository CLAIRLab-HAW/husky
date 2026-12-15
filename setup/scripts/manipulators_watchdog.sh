#!/usr/bin/env bash
# Watchdog: detects "arm reachable, but the PC-side motion link (ur_robot_driver) NOT connected". The health signal is
# the joint_state_broadcaster (JSC) stream on .../manipulators/joint_states: it publishes ONLY while the ros2_control HW
# interface is active. robot_program_running is not enough: it is the controller-side status and stays 'true' while the
# PC-side link is dead (the JSC is silent, the arm goes flat in RViz). Two cases leave the JSC silent:
#   (a) cold start with a late-powered arm: HW activation failed once, and ros2_control does not retry it.
#   (b) service restart with the arm already powered: the new HW activation fails, because the previous external
#       control instance still holds the reverse socket.
# Recovery: restart clearpath-manipulators.service and resend_robot_program. It never powers the arm (no power_on or
# brake_release: an operator decision), runs nothing at POWER_OFF and never clears a protective or safety stop.
# Invocation: manipulators-watchdog.sh <ROBOT_IP> <TOPIC> <RUN_USER> <RUN_HOME>
#   TOPIC = .../io_and_status_controller/robot_program_running; the namespace of the dashboard, the resend service
#   and the JSC topic is derived from it.
set -uo pipefail

ROBOT_IP="${1:?ROBOT_IP missing}"
TOPIC="${2:?TOPIC missing}"
RUN_USER="${3:?RUN_USER missing}"
RUN_HOME="${4:?RUN_HOME missing}"
SERVICE="clearpath-manipulators.service"
DASH_SVC="clearpath-custom-ur-dashboard.service"
COOLDOWN="${WD_COOLDOWN:-180}"          # s: no further recovery for this long after one
JS_TIMEOUT="${WD_JS_TIMEOUT:-25}"      # s: wait for a JSC message (after a manipulators restart the JSC takes up to ~15s -> generous, only >JS_TIMEOUT without a message means the motion link is really dead)
RPR_WAIT="${WD_RPR_WAIT:-15}"           # iterations: confirmation that the JSC streams again after a resend
STATE="/run/manipulators-watchdog.state"
TAG="manipulators-watchdog"
log() { echo "${TAG}: $*"; }

# Derive the namespace from the topic (.../io_and_status_controller/robot_program_running).
NS="${TOPIC%/io_and_status_controller/*}"
DASH_NS="${NS}/dashboard_client"
RESEND_SVC="${NS}/io_and_status_controller/resend_robot_program"
JS_TOPIC="${NS}/joint_states"   # joint_state_broadcaster output; alive only with an active HW interface
PLATFORM_JS_TOPIC="${NS%/manipulators}/platform/joint_states"  # fallback bus (see the health check)
DRY_RUN="${WD_DRY_RUN:-0}"      # 1 = only report what would happen (test)
RPR_TOPIC="${TOPIC}"            # robot_program_running (latched/transient_local!)
RPR_TIMEOUT="${WD_RPR_TIMEOUT:-6}"      # s: wait for the latched value
RESEND_STATE="/run/manipulators-watchdog.resend"
RESEND_COOLDOWN="${WD_RESEND_COOLDOWN:-60}"  # s: do not spam at the timer rate

# Run a ROS command as RUN_USER in the same graph. Every ros2 call runs under `timeout -k 5`: the ros2 CLI under
# rmw_zenoh ignores timeout's SIGTERM (a `timeout 3` ran 97.9 s), and a watchdog stuck in its health check never
# restarts a UR driver that died at boot.
ros_cmd() { sudo -u "$RUN_USER" env HOME="$RUN_HOME" bash -lc "source /etc/clearpath/setup.bash && $*"; }

# --- helpers: mode/safety query and trigger calls (all via the dashboard) ---
robot_mode() { ros_cmd "timeout -k 5 10 ros2 service call '${DASH_NS}/get_robot_mode' ur_dashboard_msgs/srv/GetRobotMode" 2>&1 | grep -oE 'Robotmode: [A-Z_]+' | head -1; }
safety_mode() { ros_cmd "timeout -k 5 10 ros2 service call '${DASH_NS}/get_safety_mode' ur_dashboard_msgs/srv/GetSafetyMode" 2>&1 | grep -oE 'Safetymode: [A-Z_]+' | head -1; }
# An empty answer is "unknown", not a mode: under load the dashboard client answers late or not at all (R86, an
# overloaded Zenoh router), and right after 3a it is still starting. So it retries before it gives up empty.
known_mode() {  # $1 = robot_mode | safety_mode
    local m="" _
    for _ in 1 2 3; do m="$("$1")"; [ -n "$m" ] && break; sleep 3; done
    echo "$m"
}
call_trigger() {  # $1 service path, $2 timeout(s); 0 = success=True
    local svc="$1" t="${2:-12}"
    ros_cmd "timeout -k 5 ${t} ros2 service call '${svc}' std_srvs/srv/Trigger" 2>&1 | grep -q 'success=True'
}



# --- re-ignite external control: the JSC streams, but an arm powered after the HW activation never got the external
# control program, and ros2_control does not resend it (reading ok, writing dead). Deliberately minimal: only
# resend_robot_program, only with the arm RUNNING and the safety mode NORMAL, never a driver restart or powering.
ensure_external_control() {
    ros_cmd "timeout -k 5 ${RPR_TIMEOUT} ros2 topic echo --once --qos-durability transient_local '${RPR_TOPIC}'" 2>/dev/null \
        | grep -q 'data: true' && return 0
    if [ "$DRY_RUN" = "1" ]; then
        log "DRY_RUN=1 -> external control is not up; would have sent resend_robot_program."
        return 0
    fi
    local rm_now; rm_now="$(robot_mode)"
    if [ "$rm_now" != "Robotmode: RUNNING" ]; then
        return 0   # arm not ready -> do nothing (operator decision)
    fi
    local sm_now; sm_now="$(safety_mode)"
    if [ "$sm_now" != "Safetymode: NORMAL" ]; then
        log "external control is not up, but the safety mode is '${sm_now:-unknown}' -> no resend (manual release needed)."
        return 0
    fi
    local now_r; now_r="$(date +%s)"
    if [ -f "$RESEND_STATE" ]; then
        local last_r; last_r="$(cat "$RESEND_STATE" 2>/dev/null || echo 0)"
        [ -n "$last_r" ] || last_r=0
        if [ "$(( now_r - last_r ))" -lt "$RESEND_COOLDOWN" ]; then
            return 0
        fi
    fi
    echo "$now_r" > "$RESEND_STATE"
    log "the arm is RUNNING and the JSC streams, but external control is not running (robot_program_running != true) -> resend_robot_program. NO driver restart, no powering."
    if call_trigger "${RESEND_SVC}" 20; then
        sleep 3
        if ros_cmd "timeout -k 5 ${RPR_TIMEOUT} ros2 topic echo --once --qos-durability transient_local '${RPR_TOPIC}'" 2>/dev/null | grep -q 'data: true'; then
            log "external control active again."
        else
            log "resend sent, robot_program_running not true yet - the next run checks again (cooldown ${RESEND_COOLDOWN}s)."
        fi
    else
        log "resend_robot_program failed - the next run checks again (cooldown ${RESEND_COOLDOWN}s)."
    fi
}

# 1) Is the arm reachable at all? No -> deliberately do nothing (the arm is still
#    off; the watchdog should fire ONLY on a late power-up or after a driver
#    failure, not constantly).
if ! ping -c1 -W1 "$ROBOT_IP" >/dev/null 2>&1; then
    exit 0
fi

# 2) Health check: is the PC-side motion link alive (the JSC stream, see the header)? The grace timeout is generous:
#    after a manipulators restart the JSC takes up to ~15 s, so only >JS_TIMEOUT without a message means dead.
if ros_cmd "timeout -k 5 ${JS_TIMEOUT} ros2 topic echo --once '${JS_TOPIC}'" >/dev/null 2>&1; then
    ensure_external_control    # the JSC read path is ok - but is the write path up too?
    exit 0
fi
# Fallback: the arm joints arrive on the platform bus when the patch move_arm_joint_states (boot_patches.py step 3)
# misses after an apt update. Without this branch the watchdog reads silence on a healthy robot and restarts the
# driver at the cooldown rate; the health signal is "arm joints arrive", on whichever bus.
if ros_cmd "timeout -k 5 ${JS_TIMEOUT} ros2 topic echo --once '${PLATFORM_JS_TOPIC}'" 2>/dev/null \
     | grep -q 'arm_0_shoulder_pan_joint'; then
    log "WARN: arm joints arrive on ${PLATFORM_JS_TOPIC} instead of ${JS_TOPIC} -> the stock patch move_arm_joint_states does NOT take effect (apt update?). The motion link is HEALTHY, no recovery. Check: journalctl -t clearpath-custom-setup -b"
    exit 0
fi

# 3) Check the cooldown (/run is cleared at boot -> fresh per boot).
now="$(date +%s)"
if [ -f "$STATE" ]; then
    last="$(cat "$STATE" 2>/dev/null || echo 0)"
    [ -n "$last" ] || last=0
    if [ "$(( now - last ))" -lt "$COOLDOWN" ]; then
        log "motion link dead (JSC silent), but the last recovery was < ${COOLDOWN}s ago -> waiting."
        exit 0
    fi
fi

log "arm reachable (${ROBOT_IP}), but JSC ${JS_TOPIC} silent (motion link dead) -> recovery: restart ${SERVICE} + restart external control. NO automatic powering of the arm (operator decision)."
echo "$now" > "$STATE"

# 3a) Ensure clearpath-custom-ur-dashboard.service (the mode query and the resend
#     need the dashboard client; independent of manipulators, it stays up).
if [ "$(systemctl is-active "$DASH_SVC" 2>/dev/null)" != "active" ]; then
    log "${DASH_SVC} not active -> starting it."
    systemctl start "$DASH_SVC" || true
    sleep 3
fi

# 3b) Arm switched off on purpose? No recovery and no powering (an operator decision that protects maintenance and the
#     end of the day); a driver restart against an unpowered arm would fail its HW activation and loop.
rm_mode="$(known_mode robot_mode)"
if [ -z "$rm_mode" ]; then
    # A restart while the dashboard is silent meets the same overloaded router and fails (`Unable to connect to a
    # Zenoh router`), leaving neither dashboard nor controllers.
    log "the dashboard does not answer (robot mode unknown) -> no driver restart, it would fail the same way." \
        "The next run after the cooldown checks again."
    exit 0
fi
if [ "$rm_mode" = "Robotmode: POWER_OFF" ]; then
    log "the arm is POWER_OFF (deliberately unpowered) -> no auto recovery, no powering. Power it up by hand if needed; the watchdog connects the motion link as soon as the arm is on."
    exit 0
fi

# 3c) Restart the driver (blocking). The SIGINT stop drop-in (clearpath-manipulators.service.d/override.conf.in) lets
#     the running ros2_control_node close the reverse socket in order, so the new controller manager finds it free;
#     the watchdog service's TimeoutStartSec covers a slow stop plus the recovery.
if [ "$DRY_RUN" = "1" ]; then
    log "DRY_RUN=1 -> would have restarted ${SERVICE} now + resent external control. No intervention."
    exit 0
fi
systemctl restart "$SERVICE" || log "systemctl restart ${SERVICE} did not run cleanly - continuing the recovery anyway."

# 3d) Safety check: a protective/safety stop is NOT auto-cleared (manual only).
#     During a safety stop there is no resend (the operator must release first).
sm="$(known_mode safety_mode)"
if [ -z "$sm" ]; then
    log "the safety mode is unknown (the dashboard does not answer after the restart) -> resend skipped." \
        "The next run after the cooldown checks again."
    exit 0
fi
if [ "$sm" != "Safetymode: NORMAL" ]; then
    log "the safety mode is '${sm:-unknown}' (not NORMAL) -> protective/safety stop. NOT auto-cleared, resend skipped. Manual inspection needed."
    exit 0
fi

# 3e) Resend the external control program, with retries: io_and_status_controller needs a few seconds, and service
#     discovery under rmw_zenoh is sluggish (a `ros2 service list` poll is unreliable there). A double resend from the
#     ur_state_manager's auto_recover is harmless: the program already runs, success without effect.
sent=""
for attempt in 1 2 3 4 5 6; do
    if call_trigger "${RESEND_SVC}" 20; then
        log "resend_robot_program sent (attempt ${attempt})."
        sent=1; break
    fi
    log "resend attempt ${attempt} failed; retrying."
    sleep 3
done
if [ -z "$sent" ]; then
    log "resend_robot_program failed after 6 attempts - external control not restarted. Next timer run (cooldown ${COOLDOWN}s)."
    exit 0
fi

# 3f) Verify success: the JSC streams again. More reliable than robot_program_running, because it confirms the PC-side
#     motion link, not only the controller-side program.
ok=""
for _ in $(seq 1 "${RPR_WAIT}"); do
    if ros_cmd "timeout -k 5 6 ros2 topic echo --once '${JS_TOPIC}'" >/dev/null 2>&1; then
        ok=1; break
    fi
    sleep 1
done
if [ -n "$ok" ]; then
    log "recovery successful: ${JS_TOPIC} streams again."
else
    log "resend sent, but ${JS_TOPIC} still silent. The next timer run checks again (cooldown ${COOLDOWN}s)."
fi
