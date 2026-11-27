#!/usr/bin/env python3
"""Run after sourcing planner_ws/devel/setup.bash; uses its own ROS master.

Exercises the built rollout_replanner validation service without connecting to
the vehicle's ROS master or publishing any vehicle commands.
"""
import copy
import os
from pathlib import Path
import socket
import subprocess
import tempfile
import time
import xmlrpc.client


def main():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    logdir = Path(tempfile.mkdtemp(prefix='grid-coverage-test-'))
    os.environ['ROS_MASTER_URI'] = f'http://127.0.0.1:{port}'
    os.environ['ROS_IP'] = '127.0.0.1'
    os.environ['ROS_HOSTNAME'] = 'localhost'
    os.environ['ROS_LOG_DIR'] = str(logdir)
    processes = []
    logs = []

    def launch(command, name):
        log = (logdir / (name + '.log')).open('w')
        logs.append(log)
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        processes.append(process)

    try:
        launch(['rosmaster', '--core', '-p', str(port)], 'master')
        master = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
        deadline = time.monotonic() + 10
        while True:
            try:
                master.getPid('/grid_coverage_test')
                break
            except OSError:
                if time.monotonic() > deadline:
                    raise RuntimeError('isolated ROS master did not start')
                time.sleep(0.05)

        import rospy
        import roslib.packages
        import tf2_ros
        import yaml
        from geometry_msgs.msg import PoseStamped, TransformStamped
        from nav_msgs.msg import Odometry, OccupancyGrid, Path as RosPath
        from std_msgs.msg import Bool
        from karcher_local_planner.msg import ObstacleGridLayers
        from karcher_local_planner.srv import ValidatePath

        rospy.init_node('grid_coverage_fixture', disable_signals=True)
        root = Path(__file__).resolve().parents[1]
        settings = yaml.safe_load((root / 'config/rollout_preview.yaml').read_text())
        settings['planning_frequency'] = 1.0
        rospy.set_param('/local_obstacles/use_road_boundary', True)
        executable = roslib.packages.find_node('karcher_local_planner', 'rollout_replanner')[0]
        for name, warning in [('strict', False), ('warning', True)]:
            rospy.set_param('/coverage_' + name, dict(settings, outside_grid_is_warning=warning))
            launch([executable, '__name:=coverage_' + name], name)

        tf = tf2_ros.StaticTransformBroadcaster()
        transforms = []
        for child, x in [('base_link', 10.0), ('front_link', 12.9)]:
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = 'map', child
            t.transform.translation.x = x
            t.transform.rotation.w = 1
            transforms.append(t)
        tf.sendTransform(transforms)

        def path(start, end):
            result = RosPath()
            result.header.frame_id = 'map'
            count = round((end - start) / 0.2)
            for i in range(count + 1):
                p = PoseStamped()
                p.header.frame_id = 'map'
                p.pose.position.x = start + (end - start) * i / count
                p.pose.orientation.w = 1
                result.poses.append(p)
            return result

        route_pub = rospy.Publisher(settings['route_topic'], RosPath, queue_size=1, latch=True)
        odom_pub = rospy.Publisher('/odom', Odometry, queue_size=1)
        grid_pub = rospy.Publisher('/local_obstacles/layers', ObstacleGridLayers, queue_size=1, latch=True)
        health_pub = rospy.Publisher('/local_obstacles/valid', Bool, queue_size=1, latch=True)
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.resolution = 0.1
        grid.info.width, grid.info.height = 200, 60
        grid.info.origin.position.x, grid.info.origin.position.y = 5, -3
        grid.info.origin.orientation.w = 1
        grid.data = [0] * 12000
        layers = ObstacleGridLayers(grid=copy.deepcopy(grid), boundary_grid=copy.deepcopy(grid), boundary_enabled=True)
        route_pub.publish(path(0, 60))

        def odometry(_):
            odom = Odometry()
            odom.header.stamp = rospy.Time.now()
            odom.header.frame_id = 'map'
            odom.pose.pose.orientation.w = 1
            odom_pub.publish(odom)

        timer = rospy.Timer(rospy.Duration(0.05), odometry)

        def snapshot(boundary=False, obstacle=False, healthy=True):
            sample = copy.deepcopy(layers)
            sample.grid.header.stamp = sample.boundary_grid.header.stamp = rospy.Time.now()
            # x=24.9..25.0: overlap at the far edge of the grid.
            if boundary or obstacle:
                sample.grid.data[30 * 200 + 199] = 100
            if boundary:
                sample.boundary_grid.data[30 * 200 + 199] = 100
            grid_pub.publish(sample)
            health_pub.publish(Bool(healthy))
            time.sleep(0.3)

        snapshot()
        clients = {}
        for name in ['strict', 'warning']:
            service = '/coverage_' + name + '/validate_path'
            rospy.wait_for_service(service, timeout=10)
            clients[name] = rospy.ServiceProxy(service, ValidatePath)
        # Let the latched route, transforms and first odometry reach both nodes.
        time.sleep(0.5)

        def check(name, end, valid, reason):
            response = clients[name](path(12.9, end))
            assert response.valid == valid and reason in response.reason, (name, response)
            print(f'PASS {name}: {response.reason}', flush=True)
            return response

        check('strict', 30, False, 'outside road boundary grid')
        check('strict', 22, True, 'clear')
        check('warning', 30, True, 'warning:')
        snapshot(boundary=True)
        response = check('warning', 30, False, 'road boundary')
        assert response.obstacle and response.inputs_valid
        snapshot(obstacle=True)
        response = check('warning', 30, False, 'grid collision')
        assert response.obstacle and response.inputs_valid
        snapshot(healthy=False)
        response = check('warning', 30, False, 'waiting for valid obstacle grid')
        assert not response.inputs_valid
        timer.shutdown()
        rospy.signal_shutdown('tests complete')
        print('All 6 isolated ROS service checks passed. Logs:', logdir)
    finally:
        for process in reversed(processes):
            process.terminate()
        for process in reversed(processes):
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        for log in logs:
            log.close()


if __name__ == '__main__':
    main()
