#!/usr/bin/env python3
"""Record a ROS 2 Humble drive and its experiment inputs."""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
# Keep raw camera frames, CameraInfo, detection results and waypoints.
DERIVED = (r'^/(camera/(bev|lane|detection)/image_raw|flir_camera/'
           r'(image_color|image_mono|image_rect|image_rect_color))(/.*)?$'
           r'|^/.*/(compressed|compressedDepth|theora)(/.*)?$')
PRIVATE_INTERLOCK = r'^/switch/safety/(reference|estop)$'
AUTONOMOUS_TOPICS = (
    '/switch/hybrid_cmd', '/switch/hybrid_status', '/switch/status', '/control/enable',
    '/joy', '/switch/scan_conditioned', '/commands/servo/position',
    '/commands/motor/current', '/commands/motor/brake', '/control/status', '/sensors/core',
    '/sensors/imu/raw', '/sensors/servo_position_command',
)
JOYSTICK_TOPICS = (
    '/joy', '/commands/servo/position', '/commands/motor/current', '/sensors/core',
)
GUARDED_JOYSTICK_TOPICS = (
    '/switch/status', '/switch/hybrid_status', '/switch/scan_conditioned',
    '/control/status', '/control/enable', '/track/annotation',
)
MAPPING_TOPICS = ['/scan_mapping', '/tf', '/tf_static', '/odom', '/vesc/odom',
                  '/map', '/map_metadata']


def record_bags(commands):
    stop_requested = False

    def request_stop(signum, frame):
        nonlocal stop_requested
        stop_requested = True

    previous_handlers = {sig: signal.signal(sig, request_stop)
                         for sig in (signal.SIGINT, signal.SIGTERM)}
    recorders = {}
    failed = False
    try:
        for name, command in commands.items():
            if stop_requested:
                break
            recorders[name] = subprocess.Popen(
                command, stdin=subprocess.DEVNULL, start_new_session=True)
        while not stop_requested:
            for name, recorder in recorders.items():
                if recorder.poll() is not None:
                    print(f'{name} 기록기가 먼저 종료되었습니다 (코드 {recorder.returncode}).',
                          flush=True)
                    failed = True
                    break
            if failed:
                break
            time.sleep(0.2)
    finally:
        for recorder in recorders.values():
            if recorder.poll() is None:
                recorder.send_signal(signal.SIGINT)
        for name, recorder in recorders.items():
            try:
                status = recorder.wait(timeout=30)
            except subprocess.TimeoutExpired:
                recorder.kill()
                status = recorder.wait()
            if status != 0:
                print(f'{name} 기록기 종료 코드: {status}', flush=True)
                failed = True
        for sig, handler in previous_handlers.items():
            signal.signal(sig, handler)
    return int(failed or len(recorders) != len(commands))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT / 'runs')
    parser.add_argument('--profile', type=Path, default=ROOT / 'tools/run_profile.yaml')
    parser.add_argument('--asset', type=Path, action='append', default=[],
                        help='Copy an active configuration, map YAML/image or model file. Repeatable.')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--autonomous', action='store_true',
                      help='Capture autonomous sensor and decision data, including derived camera images.')
    mode.add_argument('--joystick', choices=('direct', 'guarded'),
                      help='Record a LiDAR joystick run and export CSVs automatically.')
    mode.add_argument('--all-images', action='store_true',
                      help='Also record derived images and compressed transports.')
    mode.add_argument('--split-sensors', action='store_true',
                      help='Save raw camera and LiDAR data in separate rosbag directories.')
    parser.add_argument('--image-topic', default='/flir_camera/image_raw')
    parser.add_argument('--camera-info-topic',
                        help='Override the CameraInfo topic inferred from the image topic.')
    parser.add_argument('--scan-topic', default='/scan')
    parser.add_argument('--odom-topic', default='/vesc/odom')
    parser.add_argument('--mapping', action='store_true',
                        help='Prioritize raw scans. In split mode, add mapping topics to the LiDAR bag.')
    parser.add_argument('--guarded-drive', action='store_true', help='Omit private interlock topics to preserve controller subscriber identity checks.')
    parser.add_argument('--lidar-only', action='store_true',
                        help='In autonomous mode, omit camera topics from the bag and capture checks.')
    parser.add_argument('--export', action='store_true',
                        help='In autonomous mode, export telemetry and policy CSVs after flushing the bag.')
    args = parser.parse_args()
    if (args.lidar_only or args.export) and not args.autonomous:
        parser.error('--lidar-only and --export require --autonomous')
    track_recording = args.autonomous or args.joystick is not None
    lidar_only = args.lidar_only or args.joystick is not None
    if not shutil.which('ros2'):
        parser.error('ROS 2 환경을 먼저 source 하세요.')
    for path in [args.profile, *args.asset]:
        if not path.is_file():
            parser.error(f'파일을 찾을 수 없습니다: {path}')

    args.output.mkdir(parents=True, exist_ok=True)
    now = datetime.now(timezone.utc)
    run = Path(tempfile.mkdtemp(prefix=now.strftime('%Y%m%dT%H%M%SZ-'),
                                dir=args.output)).resolve()
    shutil.copyfile(args.profile, run / 'profile.yaml')
    assets = []
    for index, path in enumerate(args.asset):
        destination = run / 'assets' / str(index) / path.name
        destination.parent.mkdir(parents=True)
        shutil.copyfile(path, destination)
        assets.append({'source': str(path.resolve()), 'copy': str(destination.relative_to(run))})

    camera_info = args.camera_info_topic or args.image_topic.rsplit('/', 1)[0] + '/camera_info'
    record = ['ros2', 'bag', 'record', '-s', 'sqlite3', '-b', '2147483648']
    if args.split_sensors:
        camera_topics = [args.image_topic]
        if args.camera_info_topic:
            camera_topics.append(args.camera_info_topic)
        else:
            # Drivers can publish CameraInfo beside or under the image topic.
            camera_namespace = args.image_topic.rsplit('/', 1)[0]
            camera_topics.extend([f'{camera_namespace}/camera_info',
                                  f'{args.image_topic}/camera_info'])
        lidar_topics = [args.scan_topic]
        if args.mapping:
            lidar_topics.extend(topic for topic in MAPPING_TOPICS if topic != args.scan_topic)
        commands = {
            'camera': [*record, '--node-name', 'manual_camera_recorder',
                       '-o', str(run / 'camera'), *camera_topics],
            'lidar': [*record, '--node-name', 'manual_lidar_recorder',
                      '-o', str(run / 'lidar'), *lidar_topics],
        }
    else:
        command = [*record, '--all', '-o', str(run / 'bag')]
        if track_recording:
            excluded = [PRIVATE_INTERLOCK, r'^/.*/(compressed|compressedDepth|theora)(/.*)?$']
            if lidar_only:
                excluded.extend([
                    r'^/(flir_camera/.*|camera/.*|camera_cmd|switch/camera_.*|switch/camera/.*)$',
                    rf'^({re.escape(args.image_topic)}|{re.escape(camera_info)})$',
                ])
            command.extend(['--max-cache-size', '268435456'])
        else:
            excluded = [] if args.all_images else [DERIVED]
            if args.guarded_drive:
                excluded.append(PRIVATE_INTERLOCK)
        if args.mapping or args.joystick:
            excluded.append(r'^/point_cloud$')
            if not track_recording:
                command.extend(['--max-cache-size', '268435456'])
        if excluded:
            command.extend(['--exclude', '|'.join(excluded)])
    revision = subprocess.run(['git', '-C', str(ROOT), 'rev-parse', 'HEAD'],
                              capture_output=True, text=True) if shutil.which('git') else None
    manifest = {'created_utc': now.isoformat(), 'assets': assets,
                'git_head': revision.stdout.strip() if revision and not revision.returncode else None,
                'ros_domain_id': os.environ.get('ROS_DOMAIN_ID', '0')}
    if track_recording:
        if manifest['git_head']:
            diff = subprocess.run(['git', '-C', str(ROOT), 'diff', '--binary', 'HEAD'],
                                  capture_output=True)
            if not diff.returncode and diff.stdout:
                patch = run / 'source.patch'
                patch.write_bytes(diff.stdout)
                manifest['git_worktree_patch'] = patch.name
        expected = [args.scan_topic, args.odom_topic]
        if args.joystick:
            manifest['joystick_mode'] = args.joystick
            expected.extend(JOYSTICK_TOPICS)
            if args.joystick == 'guarded':
                expected.extend(GUARDED_JOYSTICK_TOPICS)
        else:
            expected.extend(AUTONOMOUS_TOPICS)
        manifest['expected_topics'] = expected
        if not lidar_only:
            manifest['expected_topics'].extend([
                args.image_topic, camera_info, '/camera/bev/image_raw',
                '/switch/camera_frame', '/camera_cmd',
            ])
        manifest['camera_recording'] = not lidar_only
        manifest['scan_topic'] = args.scan_topic
        manifest['odom_topic'] = args.odom_topic
    if args.split_sensors:
        manifest['commands'] = commands
    else:
        manifest['command'] = command
    (run / 'manifest.json').write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + '\n')
    print(f'주행 기록 폴더: {run}', flush=True)
    if args.split_sensors:
        return record_bags(commands)
    if track_recording:
        status = record_bags({'bag': command})
        counts = {}
        metadata = run / 'bag' / 'metadata.yaml'
        if metadata.is_file():
            import yaml
            info = yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
            counts = {entry['topic_metadata']['name']: entry['message_count']
                      for entry in info['topics_with_message_count']}
        missing = [topic for topic in manifest['expected_topics'] if not counts.get(topic)]
        report = {'recorder_exit_code': status, 'topic_message_counts': counts,
                  'expected_topics_without_messages': missing}
        (run / 'capture_report.json').write_text(json.dumps(report, indent=2) + '\n')
        if missing:
            print('메시지가 없는 확인 대상 토픽: ' + ', '.join(missing), flush=True)
        if (args.export or args.joystick) and counts:
            export_status = subprocess.run([
                sys.executable, str(ROOT / 'tools/export_track_run.py'), str(run),
            ]).returncode
            return status or export_status
        return status or int(not counts)
    os.execvp(command[0], command)


if __name__ == '__main__':
    raise SystemExit(main())
