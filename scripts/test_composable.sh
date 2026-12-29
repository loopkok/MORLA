#!/usr/bin/env bash
set -euo pipefail
MORLA_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MORLA_PYTHON="${MORLA_PYTHON:-python3}"
MORLA_LAYER=pure
while [[ $# -gt 0 ]]; do
  case "$1" in
    --layer) MORLA_LAYER="$2"; shift 2 ;;
    --help) echo 'test_composable.sh --layer pure|fake|external|sim|web|learning [pytest arguments]'; exit 0 ;;
    *) break ;;
  esac
done
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
if [[ "$MORLA_LAYER" == external ]]; then
  # Exercise the composable Web entry point without adding any robot packages.
  for package in morla_core morla_runtime morla_input morla_teleop morla_learning morla_data_collect morla_web_manager; do
    export PYTHONPATH="$MORLA_ROOT/src/common/$package${PYTHONPATH:+:$PYTHONPATH}"
  done
  exec "$MORLA_PYTHON" -m pytest -q "$MORLA_ROOT/src/common/morla_web_manager/test/test_external_wheel.py" "$@"
fi
for package_dir in "$MORLA_ROOT"/src/common/* "$MORLA_ROOT"/src/robots/*/*; do
  [[ -f "$package_dir/package.xml" ]] && export PYTHONPATH="$package_dir${PYTHONPATH:+:$PYTHONPATH}"
done
GAIA_DRIVER_TEST="$MORLA_ROOT/src/robots/stellarobot/morla_gaiahand_driver/test"
GAIA_SCENE_TEST="$GAIA_DRIVER_TEST/test_scene_and_data.py"
case "$MORLA_LAYER" in
  pure) exec "$MORLA_PYTHON" -m pytest -q "$GAIA_DRIVER_TEST/test_driver.py" "$GAIA_DRIVER_TEST/test_gaiahand_retargeting.py" "$MORLA_ROOT/src/common/morla_core/test/contracts" "$MORLA_ROOT/src/common/morla_runtime/test" "$MORLA_ROOT/src/common/morla_teleop/test" "$MORLA_ROOT/src/common/morla_learning/test" "$MORLA_ROOT/src/robots/dobot/morla_cr5_driver/test" "$MORLA_ROOT/src/robots/fairino/morla_fr3_driver/test" "$MORLA_ROOT/src/robots/loophand/morla_loophand_driver/test" "$MORLA_ROOT/src/robots/jodell/morla_epg_driver/test" "$MORLA_ROOT/examples/cr5_loophand/test" "$MORLA_ROOT/src/common/morla_input/test/test_quest_events.py" "$MORLA_ROOT/src/common/morla_input/test/test_quest_snapshot.py" "$MORLA_ROOT/src/common/morla_input/test/test_standard_source.py" "$MORLA_ROOT/src/common/morla_input/test/test_teleop_events.py" "$MORLA_ROOT/src/common/morla_vader5_input/test" "$@" ;;
  fake) exec "$MORLA_PYTHON" -m pytest -q "$GAIA_SCENE_TEST::test_capture" "$GAIA_SCENE_TEST::test_web_presets" "$MORLA_ROOT/src/common/morla_data_collect/test/test_composable_data.py" "$MORLA_ROOT/src/common/morla_policy_inference/tests/test_composable.py" "$MORLA_ROOT/src/common/morla_web_manager/test/test_composable_api.py" "$MORLA_ROOT/src/common/morla_web_manager/test/test_plugin_discovery.py" "$@" ;;
  sim) exec "$MORLA_PYTHON" -m pytest -q "$MORLA_ROOT/src/robots/stellarobot/gaiahand_description/test" "$GAIA_SCENE_TEST::test_mimic_scene" "$GAIA_SCENE_TEST::test_arm_mount_and_physics" "$MORLA_ROOT/src/robot_description/test" "$MORLA_ROOT/src/robots/fairino/morla_fr3_driver/test/test_fr3_sim.py" "$@" ;;
  web) exec "$MORLA_PYTHON" -m pytest -q "$GAIA_SCENE_TEST::test_web_presets" "$MORLA_ROOT/src/common/morla_web_manager/test/test_composable_api.py" "$MORLA_ROOT/src/common/morla_web_manager/test/test_plugin_discovery.py" "$MORLA_ROOT/src/robots/fairino/morla_fr3_driver/test/test_fr3_web.py" "$@" ;;
  learning) exec "$MORLA_PYTHON" -m pytest -q "$MORLA_ROOT/src/common/morla_learning/test" "$MORLA_ROOT/src/common/morla_policy_inference/tests/test_composable.py" "$@" ;;
  *) echo "Unsupported layer: $MORLA_LAYER" >&2; exit 2 ;;
esac
