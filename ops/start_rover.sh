#!/usr/bin/env bash
# start_rover / stop_rover / rover_status -- the whole real KINO with one word.
#
#   start_rover            Pi 5 services (brain, voice = mic + speaker, ESP32 wheels,
#                          sonars, teleop) -> D555 on USB -> ./rover up (camera, LiDAR,
#                          pose, SLAM, map, nav, vision, follow) -> ESP32 link (fixes the
#                          known boot miss by itself) -> faces -> one OK/FAIL list,
#                          and KINO says so on its speaker.
#   start_rover --boot     the same, run by rover-up.service at power-on: waits longer
#                          for the Pi and the camera to wake up.
#   stop_rover             park: saves the house map, stops the Jetson stack.
#                          The Pi brain + voice stay on (KINO can still talk).
#   rover_status           the OK/FAIL list only.
#
# Same file, three names (symlinks in ~/.local/bin). Log: ~/rover/logs/start_rover.log
# It never drives the robot. Before a real drive: ./rover wheels --nudge (moves ~7 cm).
set -uo pipefail
REPO=$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)
ROVER="$REPO/rover"
PI=${PI5_HOST:-10.0.0.2}
LOG="$REPO/logs/start_rover.log"
LOCK=/tmp/start_rover.lock
mkdir -p "$REPO/logs"
SSH=(ssh -n -o BatchMode=yes -o ConnectTimeout=6)

name=$(basename "$0"); cmd=start
case "$name" in stop_rover*) cmd=stop ;; rover_status*) cmd=status ;; esac
case "${1:-}" in stop|status|start) cmd=$1; shift ;; esac
BOOT=0; [ "${1:-}" = --boot ] && BOOT=1

say(){ echo "$(date +%H:%M:%S) $*"; }
# ./rover status marks a bad layer LOW / -- / SEE: at the end of its table line
layers_bad(){ echo "$1" | grep -E '^  [a-z]+ +[^ ].*( LOW| --|SEE:)'; }
pi(){ timeout 40 "${SSH[@]}" "rakhi24@$PI" "$@"; }

# KINO speaks one line on its speaker (the same topic the brain's replies use).
speak(){
  pi "source ~/ros2_ws/scripts/ros_env.sh >/dev/null 2>&1; kino_dds 0 >/dev/null 2>&1; python3 - \"$1\" <<'PY'
import sys, time, rclpy
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node('start_rover_say')
p = n.create_publisher(String, '/voice/robot_speech', 10)
t = time.time()
while p.get_subscription_count() == 0 and time.time() - t < 8:
    rclpy.spin_once(n, timeout_sec=0.2)
for s in (sys.argv[1], '<|eou|>'):
    p.publish(String(data=s)); time.sleep(0.3)
time.sleep(0.5)
PY" >/dev/null 2>&1 || true
}

FAILS=()
check(){  # check "what" ok|fail "note"
  if [ "$2" = ok ]; then printf '  %-22s OK\n' "$1"
  else printf '  %-22s FAIL  %s\n' "$1" "${3:-}"; FAILS+=("$1"); fi
}

status(){
  FAILS=()
  echo; echo "═══ KINO status ═══"
  # Pi 5
  if pi true; then
    check "Pi 5" ok
    for s in brain microros sonar teleop; do
      [ "$(pi systemctl is-active langrobo-$s)" = active ] && check "Pi $s" ok || check "Pi $s" fail "systemctl status langrobo-$s (on the Pi)"
    done
    [ "$(pi systemctl --user is-active langrobo-voice)" = active ] && check "Pi voice" ok || check "Pi voice" fail "systemctl --user status langrobo-voice"
    pi "pactl list short sources" 2>/dev/null | grep -v monitor | grep -q alsa_input && check "mic" ok || check "mic" fail "mic not plugged in?"
    pi "pactl list short sinks" 2>/dev/null | grep -q bluez_output && check "speaker" ok || check "speaker" fail "turn the Bluetooth speaker on (it reconnects by itself)"
  else
    check "Pi 5" fail "no answer on the cable ($PI)"
  fi
  # Jetson stack
  lsusb | grep -qi 'realsense' && check "D555 on USB" ok || check "D555 on USB" fail "re-plug the camera USB"
  if docker inspect -f '{{.State.Running}}' rover 2>/dev/null | grep -q true; then
    out=$("$ROVER" status 2>&1)
    bad=$(layers_bad "$out" | head -5)
    [ -z "$bad" ] && check "Jetson layers" ok || check "Jetson layers" fail "$(echo "$bad" | awk '{print $1":"$2}' | tr '\n' ' ')"
    w=$(echo "$out" | awk '/\/wheel_state/{print $(NF-1)}')
    awk -v w="${w:-0}" 'BEGIN{exit !(w+0 >= 15)}' && check "wheels (ESP32)" ok || check "wheels (ESP32)" fail "${w:-0} Hz"
    docker exec rover pgrep -f face_id_node >/dev/null 2>&1 && check "faces" ok || check "faces" fail "./rover face"
  else
    check "Jetson layers" fail "stack is not running: start_rover"
  fi
  echo
  if [ ${#FAILS[@]} -eq 0 ]; then echo "  ALL OK"; else echo "  NOT OK: ${FAILS[*]}"; fi
}

wheels_fix(){
  "$ROVER" wheels >/dev/null 2>&1 && return 0
  say "ESP32 not seen -- restarting the Pi's micro-ROS agent (the known boot miss)"
  pi "pkill -x MicroXRCEAgent" || true
  sleep 12
  "$ROVER" wheels >/dev/null 2>&1
}

start(){
  exec 9>"$LOCK"; flock -n 9 || { say "start_rover is already running (boot start?) -- wait for it, then: rover_status"; exit 1; }
  say "start_rover$([ $BOOT = 1 ] && echo " (at boot)")"
  # 1. Pi 5 on the cable
  n=$([ $BOOT = 1 ] && echo 60 || echo 15)
  for i in $(seq $n); do pi true && break; [ $i = 1 ] && say "waiting for the Pi 5 ($PI)..."; sleep 3; done
  if pi true; then
    say "Pi 5 up -- checking its services"
    for s in microros sonar teleop brain; do
      [ "$(pi systemctl is-active langrobo-$s)" = active ] || say "  ! langrobo-$s is not running on the Pi (needs sudo there: sudo systemctl restart langrobo-$s)"
    done
    [ "$(pi systemctl --user is-active langrobo-voice)" = active ] || { say "  restarting Pi voice"; pi systemctl --user restart langrobo-voice; }
  else
    say "  ! the Pi 5 does not answer -- starting the Jetson anyway"
  fi
  # 2. D555 on USB (it needs a while after power-on)
  n=$([ $BOOT = 1 ] && echo 30 || echo 5)
  for i in $(seq $n); do lsusb | grep -qi realsense && break; [ $i = 1 ] && say "waiting for the D555 on USB..."; sleep 3; done
  # 3. the Jetson stack (skip if it is already up and healthy)
  if docker inspect -f '{{.State.Running}}' rover 2>/dev/null | grep -q true && [ -z "$(layers_bad "$("$ROVER" status 2>&1)")" ]; then
    say "Jetson stack already up and healthy"
  else
    ok=0
    for try in 1 2; do
      say "rover up (try $try) -- takes ~8 min, full output in the log"
      if VIEW=0 "$ROVER" up >>"$LOG.up" 2>&1; then ok=1; break; fi
      say "  rover up failed: $(grep '✗' "$LOG.up" | tail -1)"
      [ $try = 1 ] && { "$ROVER" stop >/dev/null 2>&1; sleep 10; }
    done
    [ $ok = 1 ] || say "  ! rover up failed twice -- see $LOG.up"
  fi
  # 4. ESP32 link, 5. faces
  wheels_fix || say "  ! ESP32 still not seen after the agent restart"
  docker exec rover pgrep -f face_id_node >/dev/null 2>&1 || "$ROVER" face >/dev/null 2>&1 || say "  ! faces did not start"
  # 6. the list + KINO says it
  status
  if [ ${#FAILS[@]} -eq 0 ]; then speak "KINO is ready."
  else speak "KINO started, but ${FAILS[*]} is not working."; fi
}

stop(){
  say "stop_rover: saving the house map, stopping the Jetson stack (Pi brain + voice stay on)"
  speak "Parking. See you soon."
  "$ROVER" stop
  say "parked. start_rover brings it back."
}

case $cmd in
  start)  start 2>&1 | tee -a "$LOG" ;;
  stop)   stop 2>&1 | tee -a "$LOG" ;;
  status) status ;;
esac
