"""记录文件测试：一次记录只产生 CSV + 单个矩阵 .npy，且逐行对应（只用模拟帧与临时目录）。

    python -m unittest discover -s tests
"""

import csv
import json
import sys
import tempfile
import time
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from exo_control.recording import MatrixFile, SessionBridge, SessionRecorder  # noqa: E402
from exo_control.session_common import new_session  # noqa: E402


class RecordingTests(unittest.TestCase):
    def test_single_matrix_file_matches_csv_rows(self):
        with tempfile.TemporaryDirectory() as tmp:
            bridge = SessionBridge(tmp, new_session('test1', False))
            recorder = SessionRecorder(tmp, bridge)
            recorder.start()
            for i in range(700):
                with recorder.lock:
                    matrix = np.full((16, 7), i, dtype=np.uint16)
                    recorder.append_frame({'timestamp': time.time(), 'foot': 'left', 'grf': i}, matrix,
                                          'left', time.time_ns(), time.monotonic_ns())
                if i == 300:
                    time.sleep(1.2)  # 跨过一次按时间落盘
            csv_path, matrix_path, count = recorder.stop_and_save()
            self.assertEqual(count, 700)
            self.assertFalse(recorder.error)
            files = sorted(p.name for p in Path(bridge.directory).iterdir())
            self.assertEqual(files, sorted(['session.json', 'status.json', csv_path.name, matrix_path.name]))
            with csv_path.open(encoding='utf-8-sig') as f:
                rows = list(csv.DictReader(f))
            matrices = np.load(matrix_path)
            self.assertEqual(matrices.shape, (700, 16, 7))
            self.assertEqual(matrices.dtype, np.uint16)
            self.assertEqual([int(r['frame_seq']) for r in rows], list(range(700)))
            self.assertTrue(all(int(matrices[i, 0, 0]) == int(rows[i]['grf']) for i in range(700)))
            state = json.loads((Path(bridge.directory) / 'status.json').read_text(encoding='utf-8'))
            self.assertEqual(state['save_status'], 'completed')
            self.assertEqual(state['matrix_file'], str(matrix_path))

    def test_partial_file_is_loadable_after_crash(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'm.npy'
            matrices = MatrixFile(path)
            matrices.append([np.ones((16, 7), np.uint16)] * 3)
            matrices.sync()
            matrices.append([np.ones((16, 7), np.uint16)] * 2)  # 未更新文件头即“断电”
            matrices.f.flush()
            self.assertEqual(np.load(path).shape, (3, 16, 7))
            matrices.close()

    def test_empty_recording_is_loadable(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'm.npy'
            matrices = MatrixFile(path)
            matrices.sync()
            matrices.close()
            self.assertEqual(np.load(path).shape, (0,))


if __name__ == '__main__':
    unittest.main()
