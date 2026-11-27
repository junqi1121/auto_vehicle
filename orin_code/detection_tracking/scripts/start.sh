#!/usr/bin/env bash
# Manual launch only. Does not generate engines or touch existing launch files.
set -euo pipefail
DT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
DT_LAUNCH="$DT_ROOT/config/dt.launch"
if [ "${1:-}" = --launch-file ]; then
  if [ "$#" -lt 2 ]; then echo '--launch-file requires a path.' >&2; exit 2; fi
  DT_LAUNCH="$2"
  shift 2
fi
if [ "${1:-}" = --help ]; then
  echo 'Usage: scripts/start.sh [--launch-file PATH] [roslaunch argument:=value ...]'
  echo 'Requires a manually prepared engine and an existing ROS master.'
  echo 'Starts only the /dt detector and tracker; Ctrl-C stops this launch.'
  exit 0
fi
if [ ! -r "$DT_LAUNCH" ]; then echo "Launch file missing/unreadable: $DT_LAUNCH" >&2; exit 1; fi
if [ ! -x "$DT_ROOT/ws/devel/lib/dt_centerpoint/dt_centerpoint_node" ]; then
  echo 'Detector binary missing. Run scripts/build.sh first.' >&2; exit 1
fi
if [ ! -x "$DT_ROOT/.venv/bin/python" ]; then echo 'Private Python environment missing.' >&2; exit 1; fi
# Resolve launch settings without starting nodes or setting ROS parameters.
# Then refuse accidental replacement of an existing /dt process or publisher.
"$DT_ROOT/scripts/with_env.sh" /usr/bin/python3 -B - "$DT_LAUNCH" "$@" <<'PY'
import os, pathlib, socket, subprocess, sys, xmlrpc.client
import yaml
try:
    rendered = subprocess.check_output(['roslaunch', '--dump-params'] + sys.argv[1:], text=True)
    parameters = yaml.safe_load(rendered)
    engine_path = parameters.get('/dt/centerpoint/engine_path', '')
    engine = pathlib.Path(engine_path)
    if not engine_path or not engine.is_absolute() or not engine.is_file() or engine.stat().st_size == 0:
        sys.exit('Engine missing/invalid: ' + str(engine_path) +
                 '. Run scripts/build_engine.sh manually in a maintenance window.')
except (OSError, subprocess.CalledProcessError, yaml.YAMLError, AttributeError, TypeError) as error:
    sys.exit('Unable to resolve launch configuration: ' + str(error))
socket.setdefaulttimeout(3)
uri = os.environ.get('ROS_MASTER_URI', '')
if not uri:
    sys.exit('ROS_MASTER_URI must identify the existing vehicle ROS master.')
try:
    code, message, groups = xmlrpc.client.ServerProxy(uri).getSystemState('/dt_launch_preflight')
    if code != 1:
        raise RuntimeError(message)
    names = {node for group in groups for topic, nodes in group for node in nodes}
except Exception as error:
    sys.exit('Existing ROS master unavailable: ' + str(error))
conflicts = names & {'/dt/centerpoint', '/dt/tracker', '/dt/dt_ab3dmot'}
for topic, nodes in groups[0]:
    if topic in ('/dt/detections', '/dt/tracks', '/dt/predictions'):
        conflicts.update(nodes)
if conflicts:
    sys.exit('Already running; refusing to replace: ' + ', '.join(sorted(conflicts)))
PY
exec "$DT_ROOT/scripts/with_env.sh" roslaunch --wait "$DT_LAUNCH" "$@"
