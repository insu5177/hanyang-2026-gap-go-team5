"""Idempotently add simulated ROS 2 entrypoints to the existing setup.py.

Does not overwrite any pre-existing metadata or source files.
"""
from pathlib import Path

package_root = Path(__file__).resolve().parent
setup_path = package_root / 'setup.py'
expected = [
    package_root / 'lidar_ftg' / 'ftg_node.py',
    package_root / 'lidar_ftg' / 'scan_test_publisher.py',
    package_root / 'lidar_ftg' / 'ftg_core.py',
]
missing = [str(file) for file in expected if not file.is_file()]
if missing:
    raise SystemExit('필요한 파일이 없음 (수정 중단):\n' + '\n'.join(missing))

source = setup_path.read_text(encoding='utf-8')
marker = "'console_scripts': ["
entries = (
    "\n            'ftg_node = lidar_ftg.ftg_node:main',"
    "\n            'scan_test_publisher = lidar_ftg.scan_test_publisher:main',"
)
if source.count(marker) != 1:
    raise SystemExit('console_scripts 구간이 예상과 다름: setup.py 수정 중단')
if all(entry.strip().strip(',') in source for entry in entries.split('\n') if entry.strip()):
    print('이미 실행 항목이 등록되어 있습니다. 추가 수정 없음.')
else:
    if 'ftg_node = ' in source or 'scan_test_publisher = ' in source:
        raise SystemExit('일부 실행 항목만 등록되어 있음: 자동 수정 중단')
    backup = setup_path.with_name('setup.py.before_ftg_nodes.bak')
    if backup.exists():
        raise SystemExit('기존 백업 파일이 있음: 덮어쓰지 않고 중단')
    backup.write_text(source, encoding='utf-8')
    setup_path.write_text(source.replace(marker, marker + entries), encoding='utf-8')
    print('등록 성공: ftg_node, scan_test_publisher')
    print('백업 파일:', backup)
