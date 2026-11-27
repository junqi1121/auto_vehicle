#!/usr/bin/env bash
# Manual observation-node launch; never builds engines or starts a ROS master.
set -euo pipefail
DT_MONITOR_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
DT_MONITOR_LAUNCH="$DT_MONITOR_ROOT/ws/src/dt_collision_monitor/launch/monitor.launch"
if [ "${1:-}" = --help ]; then
  echo 'Usage: scripts/start_collision_monitor.sh [roslaunch argument:=value ...]'
  echo 'Requires the existing ROS master and the built isolated workspace.'
  echo 'Starts only /dt/collision_monitor; Ctrl-C stops only this launch.'
  echo 'Publishes /dt/collision_warning; it never commands braking or changes paths.'
  exit 0
fi
if [ ! -x "$DT_MONITOR_ROOT/.venv/bin/python" ]; then
  echo 'Private Python environment missing.' >&2
  exit 1
fi
if [ ! -r "$DT_MONITOR_ROOT/ws/devel/setup.bash" ]; then
  echo 'Isolated workspace devel setup missing; build dt_collision_monitor first.' >&2
  exit 1
fi
if [ ! -r "$DT_MONITOR_ROOT/ws/devel/lib/python3/dist-packages/dt_collision_monitor/__init__.py" ]; then
  echo 'Monitor Python package is not built in this isolated workspace; build dt_collision_monitor first.' >&2
  exit 1
fi
if [ ! -r "$DT_MONITOR_LAUNCH" ]; then
  echo "Monitor launch file missing: $DT_MONITOR_LAUNCH" >&2
  exit 1
fi

# Configuration resolution and getSystemState are read-only. The caller ID here
# does not register a node. Refuse duplicates before roslaunch can replace one.
"$DT_MONITOR_ROOT/scripts/with_env.sh" /usr/bin/python3 -B - "$DT_MONITOR_LAUNCH" "$@" <<'PY'
import os
import socket
import subprocess
import sys
import xmlrpc.client

try:
    subprocess.check_output(
        ['roslaunch', '--dump-params'] + sys.argv[1:],
        text=True, stderr=subprocess.STDOUT, timeout=15)
except (OSError, subprocess.CalledProcessError, subprocess.TimeoutExpired) as error:
    sys.exit('Unable to resolve monitor launch configuration: ' + str(error))

socket.setdefaulttimeout(3)
uri = os.environ.get('ROS_MASTER_URI', '')
if not uri:
    sys.exit('ROS_MASTER_URI must identify the existing vehicle ROS master.')
try:
    code, message, groups = xmlrpc.client.ServerProxy(uri).getSystemState(
        '/dt_collision_monitor_preflight')
    if code != 1:
        raise RuntimeError(message)
    names = {node for group in groups for topic, nodes in group for node in nodes}
except Exception as error:
    sys.exit('Existing ROS master unavailable: ' + str(error))

conflicts = names & {'/dt/collision_monitor'}
for topic, nodes in groups[0]:
    if topic == '/dt/collision_warning':
        conflicts.update(nodes)
if conflicts:
    sys.exit('Already running; refusing to replace: ' + ', '.join(sorted(conflicts)))
PY
exec "$DT_MONITOR_ROOT/scripts/with_env.sh" roslaunch --wait "$DT_MONITOR_LAUNCH" "$@"
