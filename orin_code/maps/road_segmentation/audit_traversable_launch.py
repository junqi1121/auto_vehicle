#!/usr/bin/env python3
"""Read-only ROS launch parsing: complete-area defaults with unchanged planner.

No ROS master contact, parameter writes, or process starts occur here.
"""
from workspace_runtime import activate
ROOT = activate()
import hashlib
import json
import os
from pathlib import Path
import subprocess
from resource_guard import ResourceGuard


def main():
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        os.environ['ROS_PACKAGE_PATH'] = (str(ROOT / 'ros_packages') + ':' +
                                         os.environ.get('ROS_PACKAGE_PATH', ''))
        from roslaunch.config import ROSLaunchConfig
        from roslaunch.xmlloader import XmlLoader
        from roslib.packages import find_node
        from rospkg import RosPack

        def config(path, args=None):
            value = ROSLaunchConfig()
            XmlLoader().load(str(path), value, argv=args, verbose=False)
            return value

        def node_key(node):
            return node.namespace + node.name

        def signature(node):
            fields = ('package', 'type', 'name', 'namespace', 'machine_name',
                      'args', 'respawn', 'respawn_delay', 'remap_args',
                      'env_args', 'output', 'cwd', 'launch_prefix', 'required')
            return {field: getattr(node, field, None) for field in fields}

        original_launch = Path('/home/paper/launch/5_planning.launch')
        base = config(original_launch)
        wrapped = config(ROOT / 'planning_with_road_boundary.launch')
        preview = config(ROOT / 'road_boundary_overlay.launch')
        expected = {
            '/' + consumer + '/' + field: destination
            for consumer in ('collision_detector', 'rollout_replanner')
            for field, destination in (
                ('obstacle_grid_topic', '/local_obstacles_with_curbs/grid'),
                ('obstacle_grid_valid_topic', '/local_obstacles_with_curbs/valid'))}
        changed = {
            key: {'before': param.value, 'after': wrapped.params[key].value}
            for key, param in base.params.items()
            if key in wrapped.params and wrapped.params[key].value != param.value}
        assert set(changed) == set(expected), changed
        assert all(changed[key]['after'] == value for key, value in expected.items())
        assert not set(base.params) - set(wrapped.params)
        original_nodes = {node_key(n): signature(n) for n in base.nodes}
        wrapped_nodes = {node_key(n): signature(n) for n in wrapped.nodes}
        assert all(wrapped_nodes[key] == value for key, value in original_nodes.items())
        assert wrapped.params['/rollout_replanner/collision_start_distance'].value == 5.0
        assert wrapped.params['/rollout_replanner/tracking_frame'].value == 'front_link'
        assert wrapped.params['/local_obstacles/resolution'].value == .2
        assert wrapped.params['/local_obstacles/min_points_per_cell'].value == 8
        assert not any(key.startswith(('/collision_detector/', '/rollout_replanner/'))
                       for key in preview.params)
        area_json = str(ROOT / 'outputs_traversable_area/area_boundary_segments.json')
        area_pcd = str(ROOT / 'outputs_traversable_area/Road_Boundary.pcd')
        for launch in (preview, wrapped):
            assert launch.params['/road_boundary_overlay/boundary_file'].value == area_json
            assert launch.params['/road_boundary_cloud/file_name'].value == area_pcd
            assert launch.params['/road_boundary_overlay/enable_inferred'].value is True
            assert launch.params['/road_boundary_overlay/boundary_margin_m'].value == 0.

        latest_map = str(ROOT / 'outputs_voxel_0p5/GlobalMap_XYZRGB_completed_voxel_0p5.pcd')
        map_launches = {}
        for name in ('publish_segmented_map.launch', 'publish_segmented_map_clean.launch',
                     'publish_segmented_map_height_clean.launch'):
            cfg = config(ROOT / name)
            nodes = [n for n in cfg.nodes if
                     ('cloud_pcd', '/Segmented_Map') in [tuple(p) for p in n.remap_args]]
            assert len(nodes) == 1
            node = nodes[0]
            prefix = node_key(node)
            assert cfg.params[prefix + '/file_name'].value == latest_map
            assert cfg.params[prefix + '/frame_id'].value == 'map'
            assert cfg.params[prefix + '/interval'].value == 0.
            assert cfg.params[prefix + '/latch'].value is True
            assert node.package == 'pcl_ros' and node.type == 'pcd_to_pointcloud'
            assert len(cfg.nodes) == 1  # inferred layers already in completed map
            map_launches[name] = dict(file_name=latest_map, topic='/Segmented_Map',
                                     node_type='pcl_ros/pcd_to_pointcloud',
                                     duplicate_inferred_publishers=False)

        executable = ROOT / 'ros_packages/road_boundary_tools/scripts/road_boundary_overlay'
        executables = find_node('road_boundary_tools', 'road_boundary_overlay', rospack=RosPack())
        assert executables == [str(executable.resolve())]
        assert os.access(executable, os.X_OK)
        for shell in (ROOT / 'start_road_boundary.bash', executable):
            subprocess.run(['/bin/bash', '-n', str(shell)], check=True)
        without_cloud = config(ROOT / 'road_boundary_overlay.launch', ['publish_boundary_cloud:=false'])
        assert [node_key(n) for n in without_cloud.nodes] == ['/road_boundary_overlay']
        legacy = config(ROOT / 'road_boundary_overlay.launch', [
            'boundary_file:=' + str(ROOT / 'outputs_road_boundary/boundary_segments.json'),
            'boundary_pcd:=' + str(ROOT / 'outputs_road_boundary/Road_Boundary.pcd')])
        assert legacy.params['/road_boundary_overlay/boundary_file'].value.endswith(
            '/outputs_road_boundary/boundary_segments.json')

        old_audit = json.loads((ROOT / 'outputs_road_boundary/launch_integration_audit.json').read_text())
        old_source_stamps_match = {}
        for filename in ('/home/paper/launch/5_planning.launch', '/home/paper/5_planning.bash'):
            digest = hashlib.sha256(Path(filename).read_bytes()).hexdigest()
            assert digest == old_audit['sha256'][filename]
            old_source_stamps_match[filename] = digest
        report = dict(
            passed=True,
            verification_method='Read-only ROS XmlLoader; no ROS master, parameter writes, or process control.',
            existing_parameter_changes=changed,
            unchanged_original_node_count=len(original_nodes),
            new_nodes=sorted(set(wrapped_nodes) - set(original_nodes)),
            original_stack_files_match_prior_audit=old_source_stamps_match,
            collision_start_distance_m=5.0, tracking_frame='front_link',
            obstacle_grid_resolution_m=.2, obstacle_min_points_per_cell=8,
            complete_area_boundary_json=area_json,
            complete_area_boundary_pcd=area_pcd,
            semantic_inference_enabled=True, additional_boundary_inflation_m=0.,
            latest_map_launch_defaults=map_launches,
            preview_does_not_reconfigure_planner=True,
            legacy_partial_boundary_override_test=True,
            shell_syntax_and_executable_lookup_pass=True,
            launch_sha256={name: hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
                          for name in ('planning_with_road_boundary.launch',
                                       'road_boundary_overlay.launch', 'publish_segmented_map.launch')})
        (ROOT / 'outputs_traversable_area/launch_integration_audit.json').write_text(
            json.dumps(report, indent=2) + '\n')
        print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
