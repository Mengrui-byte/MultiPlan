"""界面后台任务：把货舱流程和机舱桥接放进 QThread，进度转成 Qt 信号。

这里不含任何几何逻辑：货舱见 multiplan.cargo.pipeline，机舱见 multiplan.engine_room.bridge。
"""
import json
import sys
import threading
import traceback
from pathlib import Path

from PyQt5.QtCore import QObject, pyqtSignal

from multiplan.cargo import pipeline as cargo_pipeline
import multiplan.engine_room.bridge as engine_room_service


class PreprocessWorker(QObject):
    status = pyqtSignal(str)
    failed = pyqtSignal(str)
    finished = pyqtSignal()

    def __init__(self, data) -> None:
        super().__init__()
        self.data = data

    def run(self) -> None:
        try:
            cargo_pipeline.preprocess(self.data, emit=self.status.emit)
        except Exception as exc:
            traceback.print_exc(file=sys.stderr)
            sys.stderr.flush()
            self.failed.emit(f"预处理失败：{exc}")
        finally:
            self.finished.emit()


class GenerateIgsWorker(QObject):
    status = pyqtSignal(str)
    failed = pyqtSignal(str)
    finished = pyqtSignal()

    def __init__(self, json_path: str, cabin_targets=None) -> None:
        super().__init__()
        self.json_path = json_path
        self.cabin_targets = dict(cabin_targets or {})

    def run(self) -> None:
        # 机舱与货舱几何互不依赖：机舱在子进程里与货舱流程并行，结束前汇合。
        engine_room_job = self._start_engine_room()
        try:
            cargo_pipeline.generate(self.json_path, self.cabin_targets, emit=self.status.emit)
        except Exception as exc:
            traceback.print_exc(file=sys.stderr)
            sys.stderr.flush()
            self.failed.emit(f"生成失败：{exc}")
        finally:
            self._finish_engine_room(engine_room_job)
            self.finished.emit()

    def _start_engine_room(self):
        """按方案 7.1 决定是否生成机舱；返回 (线程, 结果) 或 None。"""
        try:
            with open(self.json_path, 'r', encoding='utf-8') as f:
                scheme = json.load(f)
            if not engine_room_service.is_enabled(scheme):
                self.status.emit("7.1 机舱生成=否，跳过机舱")
                return None
            out_dir = engine_room_service.default_output_dir()
        except Exception as exc:
            self.failed.emit(f"机舱生成失败：{exc}")
            return None

        result = {}

        def work():
            try:
                result['value'] = engine_room_service.run_engine_room(
                    scheme, Path(self.json_path), out_dir, emit=self.status.emit)
            except Exception as exc:  # 机舱失败不影响货舱
                traceback.print_exc(file=sys.stderr)
                result['error'] = exc

        thread = threading.Thread(target=work, name='engine_room', daemon=True)
        thread.start()
        return thread, result

    def _finish_engine_room(self, job) -> None:
        if job is None:
            return
        thread, result = job
        if thread.is_alive():
            self.status.emit("货舱步骤已结束，等待机舱生成完成")
        thread.join()
        if 'error' in result:
            self.failed.emit(f"机舱生成失败：{result['error']}")
