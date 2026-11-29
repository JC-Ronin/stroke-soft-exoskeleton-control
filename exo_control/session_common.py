"""跨设备实验编号和软件时间基准；不修改系统时钟。"""
from datetime import datetime
from zoneinfo import ZoneInfo
import json
import os
from pathlib import Path
import re
import threading
import time

TZ = ZoneInfo('Asia/Shanghai')
SID_PATTERN = r'\d{4}-\d{2}-\d{2}-\d{2}-\d{2}-\d{2}-\d{3}_[\w-]{1,60}'
# 实验类型：控制+步态（7 IMU）、仅控制（无 IMU）、仅步态采集（鞋垫+7 IMU，不助力）；写入文件夹名的中间段。
MODES = ('ctrl-gait', 'only-ctrl', 'only-gait')
# 按患者分目录存放的实验数据根目录（目录 A），与线上数据仓库同名；树莓派路径，电脑端只作字符串使用。
EXP_DATA_ROOT = '/home/jcronin/stroke-soft-exoskeleton-exp-data'


def shanghai(epoch_ns):
    return datetime.fromtimestamp(epoch_ns // 1_000_000_000, TZ).strftime('%Y-%m-%d-%H-%M-%S-') + f'{epoch_ns // 1_000_000 % 1000:03d}'


def valid_suffix(text, required=False):
    text = text.strip()
    if not text and required:
        raise ValueError('请填写实验后缀。')
    text = text or 'session'
    if not re.fullmatch(r'[\w-]{1,40}', text):
        raise ValueError('后缀限 1～40 个中文、字母、数字、下划线或连字符。')
    return text


def valid_patient(text):
    text = text.strip() if isinstance(text, str) else ''
    if not text:
        raise ValueError('请填写患者 ID。')
    if not re.fullmatch(r'[\w-]{1,40}', text):
        raise ValueError('患者 ID 限 1～40 个中文、字母、数字、下划线或连字符。')
    return text


def valid_sid(sid):
    if not isinstance(sid, str) or not re.fullmatch(SID_PATTERN, sid):
        raise ValueError('实验编号无效。')
    return sid


def new_session(suffix, linked, clock=None, patient_id=None, mode=None):
    suffix = valid_suffix(suffix, required=patient_id is not None)
    if mode is not None and mode not in MODES:
        raise ValueError('实验类型无效。')
    middle = mode + '_' if mode else ''
    session = {'session_id': shanghai(time.time_ns()) + '_' + middle + suffix, 'suffix': suffix,
               'linked_imu': bool(linked), 'timezone': 'Asia/Shanghai', 'schema': 1,
               'clock': clock or {}, 'created_at': shanghai(time.time_ns())}
    if patient_id is not None:
        # 有患者 ID 的会话存放在 EXP_DATA_ROOT/<患者ID>/<编号>/。
        session['patient_id'] = valid_patient(patient_id)
    if mode:
        session['mode'] = mode
    return session


def atomic_json(path, value):
    path = Path(path)
    temp = path.with_name(path.name + '.tmp-' + str(threading.get_ident()))
    with temp.open('w', encoding='utf-8') as f:
        json.dump(value, f, ensure_ascii=False, indent=2)
        f.flush()
        os.fsync(f.fileno())
    os.replace(temp, path)


class Clock:
    """单调钟锚定墙上时间，避免实验中系统校时导致时间戳跳变。"""
    def __init__(self, offset_ns=0):
        self.wall_ns = time.time_ns()
        self.mono_ns = time.monotonic_ns()
        self.offset_ns = int(offset_ns)

    def epoch(self, mono_ns=None):
        return self.wall_ns + ((time.monotonic_ns() if mono_ns is None else mono_ns) - self.mono_ns) - self.offset_ns

    def metadata(self):
        return {'anchor_source_epoch_ns': self.wall_ns, 'anchor_monotonic_ns': self.mono_ns,
                'subtract_offset_ns': self.offset_ns,
                'basis': 'laptop_wall_clock_estimate_anchored_to_monotonic',
                'not_hardware_synchronized': True}
