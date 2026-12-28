# sdio_harness_lib.sh — process handling shared by the tests/sdio_*.sh bench
# harnesses. Sourced, not run. Needs BOARD, BOARD_DIR, SSH, SUDO and OUT set.
#
# Every demo a harness starts, here or on the board, writes its own PID to a
# file before it execs, and is only ever signalled through that file. A bench
# or a board can be running someone else's txdemo; nothing here kills by name.

# remote_cmd <tag> <command...> — the command line to hand to ssh so that the
# demo records its PID on the board and then replaces the shell.
remote_cmd() {
  local tag="$1"
  shift
  printf 'cd %s && echo $$ > .harness_%s.pid && exec env %s' \
    "$BOARD_DIR" "$tag" "$*"
}

# remote_signal <tag> <signal> — 0 if the recorded process was signalled.
remote_signal() {
  $SSH "$BOARD" "f=$BOARD_DIR/.harness_$1.pid; p=\$(cat \$f 2>/dev/null) && \
    rm -f \$f && kill -$2 \$p" 2>/dev/null
}

# local_run <tag> <command...> — run a bench-side demo under $SUDO, PID in
# $OUT/.harness_<tag>.pid. Foreground; append & to background it.
local_run() {
  local tag="$1"
  shift
  # shellcheck disable=SC2016  # $$ and $0 are the inner shell's
  $SUDO sh -c 'echo $$ > "$0"; exec "$@"' "$OUT/.harness_$tag.pid" "$@"
}

# local_signal <tag> <signal>
local_signal() {
  local f="$OUT/.harness_$1.pid" p
  p=$(cat "$f" 2>/dev/null) || return 1
  rm -f "$f"
  $SUDO kill "-$2" "$p" 2>/dev/null
}

# wait_bounded <pid> <seconds> — 0 once the background job has ended.
wait_bounded() {
  local i=0
  while kill -0 "$1" 2>/dev/null; do
    i=$((i + 1))
    [ "$i" -le $(($2 * 5)) ] || return 1
    sleep 0.2
  done
  wait "$1" 2>/dev/null
  return 0
}
