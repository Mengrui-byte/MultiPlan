"""项目路径。MultiPlan/ 是项目根：方案 JSON 里的相对路径、data/ 工作目录都相对它。"""
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
DATA_DIR = PROJECT_ROOT / "data"
ENGINE_ROOM_ROOT = PROJECT_ROOT / "engine_room"
