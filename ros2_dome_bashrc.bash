#!/bin/bash
echo "[running ~/rosutils/ros2_dome_bashrc.bash]"

# Paths consistent across all DOME-family computers (robots and remotes).
# Assumes consistent repo layout: ~/ros2_ws/src/dome_*/
#
# Every var below is `${VAR:-default}`, not a plain `export VAR=default`, so
# a machine whose config actually differs (e.g. a robot with a non-oak
# camera) can export its own value in its local ~/.bashrc *before* sourcing
# the role script, and that value wins instead of being clobbered here.

export DOME_CAMERA=${DOME_CAMERA:-oak}
export DOME_PIPER_MODEL_PATH=${DOME_PIPER_MODEL_PATH:-~/ros2_ws/src/dome_control/piper_model/en_US-lessac-medium.onnx}
export DOME_PIPER_BIN=${DOME_PIPER_BIN:-~/ros2_ws/src/dome_control/bin/piper/piper}
export DOME_VOICE_CONFIG=${DOME_VOICE_CONFIG:-~/ros2_ws/src/dome_voice/config/voice_config.yaml}
export DOME_VISION_CONFIG=${DOME_VISION_CONFIG:-~/ros2_ws/src/dome_vision/dome_vision_ros/config/roboflow_oak.yaml}
export DOME_SPIN_SURVEY_MAP=${DOME_SPIN_SURVEY_MAP:-$DOME_HOME/spin_survey_map.json}
