"""실행 설정 기록 (v8 P-4). 원본 설정 파일과 실행 때 실제로 적용한 설정을 구분해 남긴다. 판단에는 쓰지 않는다.

    cfg, man = run_manifest.effective_config(overrides={"input.mode": "versus"}, reason="...", data_mode="versus")
    ... 엔진 실행 ...
    결과 파일에 man을 함께 저장

기록 항목: config_version, original_config_sha256, effective_config_sha256, configured_mode, runtime_mode,
          overridden_keys, override_reason, data_mode, mode_check, warnings
- 덮어쓴 설정은 config.validate를 다시 거친다 (지원하지 않는 모드 등은 ConfigError).
- data_mode(기록 메타에서 확인한 시뮬레이터 모드)와 runtime_mode가 다르면 mode_check = MISMATCH와 경고를 남긴다.
  data_mode를 모르면 UNKNOWN. 어느 경우에도 값을 고쳐 주지 않는다.
- effective_config_sha256는 정렬된 JSON 직렬화의 해시라 원본 파일 바이트 해시와 직접 비교하지 않는다
  (덮어쓴 키가 없으면 effective_equals_original = true로 따로 표시).
"""
from __future__ import annotations

import copy
import hashlib
import json
from typing import Optional

from . import config as _config


def _canon(cfg: dict) -> str:
    return hashlib.sha256(json.dumps(cfg, sort_keys=True, ensure_ascii=False, separators=(",", ":")).encode("utf-8")).hexdigest()


def _get(d: dict, dotted: str):
    cur = d
    for k in dotted.split("."):
        if not isinstance(cur, dict) or k not in cur:
            raise KeyError(dotted)
        cur = cur[k]
    return cur


def _set(d: dict, dotted: str, value):
    keys = dotted.split(".")
    cur = d
    for k in keys[:-1]:
        if not isinstance(cur, dict) or k not in cur:
            raise KeyError(dotted)
        cur = cur[k]
    if keys[-1] not in cur:
        raise KeyError(dotted)            # 없는 키를 새로 만들지 않는다 (오타가 조용히 무시되는 것 방지)
    cur[keys[-1]] = value


def effective_config(path: str = _config.DEFAULT_PATH, overrides: Optional[dict] = None, reason: Optional[str] = None,
                     data_mode: Optional[str] = None) -> tuple[dict, dict]:
    with open(path, "rb") as f:
        raw = f.read()
    original = _config.validate(json.loads(raw.decode("utf-8")))
    cfg = copy.deepcopy(original)
    overrides = dict(overrides or {})
    if overrides and not reason:
        raise ValueError("설정을 덮어쓰면 override_reason이 필요하다")
    changed = []
    for k, v in overrides.items():
        before = _get(cfg, k)
        _set(cfg, k, v)
        changed.append({"key": k, "original": before, "effective": v})
    cfg = _config.validate(cfg)          # 덮어쓴 값도 같은 규칙으로 검사
    configured, runtime = original["input"]["mode"], cfg["input"]["mode"]
    warnings = []
    if data_mode is None:
        check = "UNKNOWN"
        warnings.append("기록의 시뮬레이터 모드를 모름 → 모드 일치 확인 안 함")
    elif data_mode == runtime:
        check = "MATCH"
    else:
        check = "MISMATCH"
        warnings.append(f"실행 모드 {runtime!r} ≠ 기록의 시뮬레이터 모드 {data_mode!r}: 아군 상태 출처가 달라 판단 보류가 늘 수 있음")
    if configured != runtime:
        warnings.append(f"설정 파일 모드 {configured!r}를 실행 중 {runtime!r}로 덮어씀")
    man = {
        "config_path": path.replace("\\", "/"), "config_version": original.get("param_version"),
        "original_config_sha256": hashlib.sha256(raw).hexdigest(),
        "original_config_canonical_sha256": _canon(original),
        "effective_config_sha256": _canon(cfg), "effective_equals_original": _canon(cfg) == _canon(original),
        "configured_mode": configured, "runtime_mode": runtime, "data_mode": data_mode, "mode_check": check,
        "overridden_keys": changed, "override_reason": reason if overrides else None, "warnings": warnings,
    }
    return cfg, man
