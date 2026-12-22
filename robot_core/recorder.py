from __future__ import annotations

import base64
import json
from pathlib import Path
from typing import Iterable

from robot_core.runtime import Envelope, RuntimeMessage


def _encode_payload(value: object) -> object:
  if isinstance(value, bytes):
    return {"__bytes_b64__": base64.b64encode(value).decode("ascii")}
  if isinstance(value, dict):
    return {str(k): _encode_payload(v) for k, v in value.items()}
  if isinstance(value, list):
    return [_encode_payload(v) for v in value]
  return value


def _decode_payload(value: object) -> object:
  if isinstance(value, dict):
    if "__bytes_b64__" in value:
      return base64.b64decode(str(value["__bytes_b64__"]))
    return {str(k): _decode_payload(v) for k, v in value.items()}
  if isinstance(value, list):
    return [_decode_payload(v) for v in value]
  return value


def _encode(msg: RuntimeMessage) -> dict[str, object]:
  e = msg.envelope
  return {
    "topic": e.topic,
    "source": e.source,
    "sequence": e.sequence,
    "monotonic_time_ns": e.monotonic_time_ns,
    "trace_id": e.trace_id,
    "schema": e.schema,
    "payload": _encode_payload(msg.payload),
  }


def _decode(row: dict[str, object]) -> RuntimeMessage:
  env = Envelope(
    topic=str(row["topic"]),
    source=str(row["source"]),
    sequence=int(row["sequence"]),
    monotonic_time_ns=int(row["monotonic_time_ns"]),
    trace_id=str(row["trace_id"]),
    schema=str(row["schema"]),
  )
  payload = _decode_payload(dict(row["payload"]))  # type: ignore[arg-type]
  if not isinstance(payload, dict):
    raise ValueError("decoded payload must be a dict")
  return RuntimeMessage(envelope=env, payload=payload)


def encode_message(msg: RuntimeMessage) -> dict[str, object]:
  """One trace row as a JSON-serialisable dict (the JSONL line format)."""
  return _encode(msg)


def _encode_unknown(value: object) -> object:
  return _encode_payload(value) if isinstance(value, bytes) else str(value)


_LINE_ENCODER = json.JSONEncoder(separators=(",", ":"), default=_encode_unknown)


def encode_line(msg: RuntimeMessage) -> str:
  """One JSONL trace line, newline included.

  Leaves the walk over the payload to the JSON encoder, which is several times faster than
  `encode_message` on a LiDAR scan. Only keys JSON cannot hold need that slower path.
  """
  e = msg.envelope
  row = {
    "topic": e.topic,
    "source": e.source,
    "sequence": e.sequence,
    "monotonic_time_ns": e.monotonic_time_ns,
    "trace_id": e.trace_id,
    "schema": e.schema,
    "payload": msg.payload,
  }
  try:
    return _LINE_ENCODER.encode(row) + "\n"
  except TypeError:
    return json.dumps(encode_message(msg), separators=(",", ":"), default=str) + "\n"


def decode_message(row: dict[str, object]) -> RuntimeMessage:
  return _decode(row)


def write_jsonl(path: str | Path, messages: Iterable[RuntimeMessage]) -> None:
  p = Path(path)
  p.parent.mkdir(parents=True, exist_ok=True)
  with p.open("w", encoding="utf-8") as f:
    for msg in messages:
      f.write(json.dumps(_encode(msg), separators=(",", ":")) + "\n")


def read_jsonl(path: str | Path) -> list[RuntimeMessage]:
  p = Path(path)
  out: list[RuntimeMessage] = []
  with p.open("r", encoding="utf-8") as f:
    for line in f:
      if not line.strip():
        continue
      out.append(_decode(json.loads(line)))
  return out
