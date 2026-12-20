import json
import re
from typing import Any, List, Optional


NUMERIC_RE = re.compile(r"^[+-]?(?:\d+(?:\.\d*)?|\.\d+)$")
INTEGER_RE = re.compile(r"^[+-]?\d+$")


def parse_scalar(raw: Any) -> Any:
    if not isinstance(raw, str):
        return raw

    text = raw.strip()
    if text == "":
        return ""
    if INTEGER_RE.fullmatch(text):
        return int(text)
    if NUMERIC_RE.fullmatch(text):
        return float(text)
    return text


def value_to_text(value: Any) -> str:
    if value is None:
        return ""
    if isinstance(value, list):
        return ", ".join(value_to_text(item) for item in value)
    return str(value)


def parse_value_list(raw: str) -> Optional[List[Any]]:
    text = raw.strip()
    if not text:
        return None

    if text.startswith("[") and text.endswith("]"):
        try:
            parsed = json.loads(text)
            if isinstance(parsed, list):
                return [parse_scalar(value_to_text(item)) for item in parsed]
        except json.JSONDecodeError:
            pass

    normalized = text
    for old, new in {
        "，": ",",
        "、": ",",
        "；": ",",
        ";": ",",
        "\n": ",",
        "\t": ",",
    }.items():
        normalized = normalized.replace(old, new)

    parts = []
    for chunk in normalized.split(","):
        parts.extend(part for part in chunk.split(" ") if part)
    return [parse_scalar(part) for part in parts if part.strip()]
