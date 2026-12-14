"""Explicit, per-side palm group assignment, independent of Qt and ROS."""
import json
from pathlib import Path

POSITIONS = ('thumb_side', 'center', 'pinky_side')
POSITION_LABELS = ('拇指侧', '掌中', '小指侧')


def load_mapping(path=None):
    if path is None:
        return {side: list(POSITIONS) for side in ('left', 'right')}
    data = json.loads(Path(path).read_text(encoding='utf-8'))
    if not isinstance(data, dict) or set(data) != {'left', 'right'}:
        raise ValueError('映射文件必须包含 left 和 right 两只手')
    for side, values in data.items():
        if not isinstance(values, list) or len(values) != 3 or set(values) != set(POSITIONS):
            raise ValueError(f'{side}: 三组必须分别对应 thumb_side、center、pinky_side')
    return data


def assign_position(mapping, group, position):
    """Swap assignments so every physical position remains unique."""
    previous_group = mapping.index(position)
    mapping[previous_group], mapping[group] = mapping[group], mapping[previous_group]


def save_mapping(path, mapping):
    Path(path).write_text(json.dumps(mapping, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
