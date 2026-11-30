#!/usr/bin/env bash
# Runs the Carrot web remote access connector (cloudflared) while remote access is on.
# Started by launch_chffrplus.sh next to the Carrot web watchdog, outside manager: a fork of the live manager
# mid-drive hangs on this kernel (docs/rc2_midrive_swap_20261129.md). Carrot web only writes files under
# REMOTE_DIR (enabled, tunnel_token, the pinned binary); this loop starts, restarts and stops the connector.
# See docs/carrot_remote_access_20261129.md.
set -u

REMOTE_DIR="${CARROT_REMOTE_DIR:-/data/carrot/remote}"
BIN="${CARROT_REMOTE_BIN:-$REMOTE_DIR/cloudflared}"
PID_FILE="${CARROT_REMOTE_PID_FILE:-/tmp/carrot_remote_watchdog.pid}"
LOCK_FILE="${CARROT_REMOTE_LOCK_FILE:-/tmp/carrot_remote_watchdog.lock}"
LOG_FILE="${CARROT_REMOTE_LOG_FILE:-/tmp/carrot_remote.log}"
POLL_S="${CARROT_REMOTE_POLL_S:-3}"
LOG_MAX_BYTES=1048576

if command -v flock >/dev/null 2>&1; then
  exec 9>"$LOCK_FILE"
  if ! flock -n 9; then
    exit 0
  fi
fi

existing_pid="$(cat "$PID_FILE" 2>/dev/null || true)"
if [ -n "$existing_pid" ] && [ "$existing_pid" != "$$" ] && kill -0 "$existing_pid" >/dev/null 2>&1; then
  exit 0
fi
printf '%s\n' "$$" > "$PID_FILE"

child=""
child_token_mtime=""
started_at=0
backoff=2

stop_child() {
  if [ -n "$child" ] && kill -0 "$child" >/dev/null 2>&1; then
    kill -TERM "$child" >/dev/null 2>&1
    for _ in 1 2 3 4 5 6 7 8 9 10; do
      kill -0 "$child" >/dev/null 2>&1 || break
      sleep 0.5
    done
    kill -KILL "$child" >/dev/null 2>&1
  fi
  [ -n "$child" ] && wait "$child" 2>/dev/null
  child=""
}

cleanup() {
  stop_child
  current_pid="$(cat "$PID_FILE" 2>/dev/null || true)"
  [ "$current_pid" = "$$" ] && rm -f "$PID_FILE"
}
trap cleanup EXIT
trap 'exit 0' INT TERM

binary_verified() {
  # Run only the pinned connector: its digest must match the one Carrot web recorded after checking it.
  local want have
  want="$(cat "$REMOTE_DIR/cloudflared.sha256" 2>/dev/null || true)"
  [ ${#want} -eq 64 ] || return 1
  have="$( (sha256sum "$BIN" 2>/dev/null || shasum -a 256 "$BIN" 2>/dev/null) | cut -d' ' -f1)"
  [ "$have" = "$want" ]
}

rotate_log() {
  if [ -f "$LOG_FILE" ] && [ "$(wc -c < "$LOG_FILE" 2>/dev/null || echo 0)" -gt "$LOG_MAX_BYTES" ]; then
    tail -c 262144 "$LOG_FILE" > "$LOG_FILE.tmp" 2>/dev/null && mv -f "$LOG_FILE.tmp" "$LOG_FILE"
  fi
}

# The connector writes into a pipe read here, and every line reopens the log, so rotation always holds (a child
# writing straight into the file would keep filling the unlinked old inode after a rotation).
bounded_log() {
  local line
  while IFS= read -r line; do
    rotate_log
    printf '%s\n' "$line" >> "$LOG_FILE"
  done
}

token_mtime() {
  stat -c %Y "$REMOTE_DIR/tunnel_token" 2>/dev/null || stat -f %m "$REMOTE_DIR/tunnel_token" 2>/dev/null || echo ""
}

while true; do
  rotate_log

  if [ -f "$REMOTE_DIR/enabled" ] && [ -s "$REMOTE_DIR/tunnel_token" ] && [ -s "$REMOTE_DIR/config.yml" ] && [ -x "$BIN" ]; then
    mtime="$(token_mtime)"
    if [ -n "$child" ] && [ "$mtime" != "$child_token_mtime" ]; then
      echo "[carrot_remote] tunnel token changed; restarting connector" >> "$LOG_FILE"
      stop_child
      backoff=2
    fi
    if [ -z "$child" ] || ! kill -0 "$child" >/dev/null 2>&1; then
      if [ -n "$child" ]; then
        wait "$child" 2>/dev/null
        echo "[carrot_remote] connector exited; retry in ${backoff}s" >> "$LOG_FILE"
        child=""
        sleep "$backoff"
        backoff=$(( backoff < 60 ? backoff * 2 : 60 ))
        continue
      fi
      if ! binary_verified; then
        echo "[carrot_remote] connector digest mismatch; not starting" >> "$LOG_FILE"
        sleep 30
        continue
      fi
      child_token_mtime="$mtime"
      TUNNEL_TOKEN="$(cat "$REMOTE_DIR/tunnel_token")" nice -n 10 "$BIN" tunnel --no-autoupdate --loglevel warn \
        --config "$REMOTE_DIR/config.yml" run > >(bounded_log) 2>&1 < /dev/null &
      child=$!
      started_at=$(date +%s)
      echo "[carrot_remote] connector started pid ${child}" >> "$LOG_FILE"
    elif [ $(( $(date +%s) - started_at )) -gt 120 ]; then
      backoff=2
    fi
  else
    if [ -n "$child" ]; then
      echo "[carrot_remote] remote access off; stopping connector" >> "$LOG_FILE"
      stop_child
    fi
    backoff=2
  fi
  sleep "$POLL_S"
done
