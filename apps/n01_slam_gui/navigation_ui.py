"""GUI descriptions and read-only inspection of recorded sensor sources."""
from pathlib import Path
import math
import yaml


def slam_selection(fast_lio, task):
    """Describe a mapping or PCD localization task."""
    if task not in ('建图', '定位'):
        raise ValueError('未知建图定位任务')
    mapping = task == '建图'
    return dict(backend='fast_lio' if fast_lio else 'vendor', task=task,
                engine_mode='mapping' if mapping else 'loc',
                record_bag=mapping, needs_pcd=not mapping, navigation_allowed=not mapping)


def workflow_help(fast_lio):
    backend = '自部署 FAST-LIO2' if fast_lio else '甲方 SLAM3D Lite'
    return dict(summary=f'{backend} · 离线地图流程',
                workflow='① 选择 PCD → ② 启动定位并自动加载 PCD/重定位 → '
                         '③ 启动导航并实时融合地图；停止导航时可保存更新后的地图。',
                map_action=localization_help(fast_lio)['map_action'])


def mapping_ready(status, receive_age):
    try:
        source_age = float(status.get('source_status_age_s', 'inf'))
    except (AttributeError, TypeError, ValueError):
        return False
    return bool(isinstance(status, dict)
                and status.get('readiness_semantics') == 'mapping_session_and_fresh_pose'
                and status.get('session') == 'mapping'
                and status.get('status_mapping_valid') == 'true'
                and status.get('mapping_pose_available', status.get('mapping_pose_fresh')) == 'true'
                and -0.2 <= source_age <= 1.0
                and receive_age is not None and 0 <= receive_age <= 1.0)


def localization_help(fast_lio=False):
    if fast_lio:
        return {
            'summary': '自部署 FAST-LIO2 · 离线地图定位，PCD + 当前雷达 / IMU',
            'workflow': '先选择 PCD → 启动定位自动执行 3D-BBS/ICP → 设置初始位姿 → 自动跟踪 → 启动导航。运行中可“加载/切换地图”。',
            'map_action': '加载/切换地图（自动重启 FAST-LIO2 定位 desk）',
        }
    return {
        'summary': '甲方 SLAM3D Lite · 离线地图定位，PCD + 当前雷达 / IMU',
        'workflow': '先选择 PCD → 启动定位自动加载 PCD 并激活重定位 → 设置初始位姿 → 匹配成功后进入跟踪 → 启动导航。',
        'map_action': '加载/切换地图（load_map → activate_localization）',
    }


def inspect_bag(path):
    """Read metadata and file presence only; never replay or publish messages."""
    directory = Path(path).expanduser().resolve(strict=True)
    metadata = directory if directory.name == 'metadata.yaml' else directory / 'metadata.yaml'
    if not metadata.is_file():
        raise ValueError('请选择含 metadata.yaml 的 rosbag2 目录')
    directory = metadata.parent
    if metadata.stat().st_size > 4 * 1024 * 1024:
        raise ValueError('bag 元数据过大')
    try:
        with metadata.open() as stream:
            info = yaml.safe_load(stream)['rosbag2_bagfile_information']
    except (yaml.YAMLError, TypeError, KeyError) as exc:
        raise ValueError('bag 元数据格式无效') from exc
    files = info.get('relative_file_paths', [])
    if not files or any(not (directory / name).is_file() for name in files):
        raise ValueError('bag 数据文件缺失，不能用于完整回放')
    count = int(info['message_count'])
    duration = int(info['duration']['nanoseconds']) / 1e9
    if count <= 0 or duration <= 0:
        raise ValueError('bag 没有有效记录')
    topics = {t['topic_metadata']['name']: int(t['message_count'])
              for t in info['topics_with_message_count']}
    warnings = []
    if not topics.get('/livox/lidar') or not topics.get('/livox/imu'):
        warnings.append('原始雷达或 IMU 缺失，不能直接作为当前 FAST-LIO2 回放输入')
    elif topics.get('/imu/data', 0) > 2 * topics['/livox/imu']:
        warnings.append('原始 IMU 记录明显少于滤波 IMU，重建前需检查时间连续性')
    return {'path': str(directory), 'duration_s': duration, 'message_count': count,
            'topics': topics, 'warnings': warnings}


def route_summary(route):
    points=route['points']
    names=' → '.join(p['name'] for p in points[:5])
    if len(points)>5:names+=' …'
    lengths=[math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(points,points[1:])]
    distance=' / '.join(f'{d:.2f}m' for d in lengths[:4]) or '单站'
    waits=' / '.join(f'{p["wait_s"]:g}s' for p in points[:5])
    end='结束后再回首点' if route['return_to_start'] else '终点结束，不再返回'
    return f'先到 {points[0]["name"]}，再按 {names} 执行 · 站间 {distance} · 各站停留 {waits} · {end}'
