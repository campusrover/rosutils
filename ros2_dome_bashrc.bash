#!/bin/bash
case $- in *i*) echo "[running ~/rosutils/ros2_dome_bashrc.bash]";; esac

# Paths consistent across all DOME-family computers (robots and remotes).
# Assumes consistent repo layout: ~/ros2_ws/src/dome_*/
#
# Every var below is `${VAR:-default}`, not a plain `export VAR=default`, so
# a machine whose config actually differs (e.g. a robot with a non-oak
# camera) can export its own value in its local ~/.bashrc *before* sourcing
# the role script, and that value wins instead of being clobbered here.

export DOME_CAMERA=oak
export DOME_PIPER_MODEL_PATH=~/ros2_ws/src/dome_control/piper_model/en_US-lessac-medium.onnx
export DOME_PIPER_BIN=~/ros2_ws/src/dome_control/bin/piper/piper
export DOME_SPIN_SURVEY_MAP=$DOME_HOME/spin_survey_map.json

# dm: run one of dome2's make targets from any directory (dome2 F16).
# `dm help` lists them; `dm explore MAP=kitchen`, `dm station`, `dm backlog`.
dm() { make --no-print-directory -C ~/ros2_ws/src/dome2 "$@"; }

# `dm <Tab>` completes the targets, read from dome2's Makefile.
_dm_targets() {
  local targets
  targets=$(sed -n 's/^\([a-z-]*\):.*## .*/\1/p' ~/ros2_ws/src/dome2/Makefile)
  COMPREPLY=($(compgen -W "help $targets" -- "${COMP_WORDS[COMP_CWORD]}"))
}
case $- in *i*) complete -F _dm_targets dm;; esac
