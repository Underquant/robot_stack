"""Declarative parameter completion, coercion, and validation.

This module is deliberately dependency-free.  It is useful for robot parameter
pages, ROS YAML generation, device configuration, and migration from older JSON
stores where fields may be missing or have obsolete types.

The accepted schema follows the shape already used by the Android/backend
parameter pages::

    [
        {
            "key": "motion",
            "label": "Motion",
            "groups": [
                {
                    "key": "drive",
                    "label": "Drive",
                    "columns": 2,
                    "fields": [
                        {
                            "key": "max_speed",
                            "type": "number",
                            "default": 1.0,
                            "min": 0.1,
                            "max": 3.0,
                        }
                    ],
                }
            ],
        }
    ]
"""

from __future__ import annotations

import copy
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any


_FIELD_TYPES = frozenset({"number", "boolean", "selection", "string", "any"})


@dataclass(frozen=True)
class ParameterIssue:
    """One ignored or invalid parameter encountered during completion."""

    group: str
    key: str
    code: str
    message: str
    value: Any = None

    def as_dict(self) -> dict[str, Any]:
        return {
            "group": self.group,
            "key": self.key,
            "code": self.code,
            "message": self.message,
            "value": self.value,
        }


@dataclass(frozen=True)
class ParameterCompletion:
    """Result returned by :meth:`ParameterCompleter.complete`."""

    values: dict[str, dict[str, Any]]
    filled: tuple[str, ...]
    dropped: tuple[ParameterIssue, ...]
    invalid: tuple[ParameterIssue, ...]

    @property
    def ok(self) -> bool:
        return not self.invalid

    def as_dict(self) -> dict[str, Any]:
        return {
            "values": copy.deepcopy(self.values),
            "filled": list(self.filled),
            "dropped": [issue.as_dict() for issue in self.dropped],
            "invalid": [issue.as_dict() for issue in self.invalid],
            "ok": self.ok,
        }


def _choice_values(field: Mapping[str, Any]) -> tuple[Any, ...]:
    options = field.get("options")
    if options is not None:
        if not isinstance(options, Sequence) or isinstance(options, (str, bytes)):
            raise ValueError("selection options must be a sequence")
        values = []
        for option in options:
            if not isinstance(option, Mapping) or "value" not in option:
                raise ValueError("selection option must contain value")
            values.append(option["value"])
        return tuple(values)
    choices = field.get("choices", ())
    if not isinstance(choices, Sequence) or isinstance(choices, (str, bytes)):
        raise ValueError("selection choices must be a sequence")
    return tuple(choices)


def validate_parameter_value(field: Mapping[str, Any], value: Any) -> str | None:
    """Return a human-readable validation error, or ``None`` when valid."""

    field_type = str(field.get("type") or "any")
    label = str(field.get("label") or field.get("key") or "parameter")
    if field_type == "number":
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return f"{label} must be numeric"
        number = float(value)
        if not math.isfinite(number):
            return f"{label} must be finite"
        minimum = field.get("min")
        maximum = field.get("max")
        if minimum is not None and number < float(minimum):
            return f"{label} must be >= {minimum}"
        if maximum is not None and number > float(maximum):
            return f"{label} must be <= {maximum}"
    elif field_type == "boolean":
        if not isinstance(value, bool):
            return f"{label} must be boolean"
    elif field_type == "selection":
        if value not in _choice_values(field):
            return f"{label} must be one of the declared choices"
    elif field_type == "string":
        if not isinstance(value, str):
            return f"{label} must be a string"
        max_length = field.get("maxLength")
        if max_length is not None and len(value) > int(max_length):
            return f"{label} exceeds maxLength={max_length}"
    elif field_type != "any":
        return f"{label} has unsupported type: {field_type}"
    return None


def coerce_parameter_value(
    field: Mapping[str, Any],
    raw: Any,
) -> tuple[bool, Any]:
    """Convert JSON/text data to the declared native type without clamping."""

    field_type = str(field.get("type") or "any")
    if field_type == "any":
        return True, raw
    if field_type == "boolean":
        if isinstance(raw, bool):
            return True, raw
        if isinstance(raw, (int, float)) and not isinstance(raw, bool) and raw in (0, 1):
            return True, bool(raw)
        if isinstance(raw, str):
            text = raw.strip().lower()
            if text in ("true", "1"):
                return True, True
            if text in ("false", "0"):
                return True, False
        return False, None
    if field_type == "number":
        if isinstance(raw, bool):
            return False, None
        if isinstance(raw, int):
            return True, raw
        if isinstance(raw, float):
            return (True, raw) if math.isfinite(raw) else (False, None)
        try:
            text = str(raw).strip()
            value = (
                int(text)
                if text and "." not in text and "e" not in text.lower()
                else float(text)
            )
        except (TypeError, ValueError):
            return False, None
        if isinstance(value, float) and not math.isfinite(value):
            return False, None
        return True, value
    if field_type == "selection":
        choices = _choice_values(field)
        if raw in choices:
            return True, raw
        if isinstance(raw, str):
            text = raw.strip()
            for choice in choices:
                if str(choice) == text:
                    return True, choice
        return False, None
    if field_type == "string":
        if isinstance(raw, str):
            return True, raw
        if isinstance(raw, (int, float)) and not isinstance(raw, bool):
            return True, str(raw)
        return False, None
    return False, None


class ParameterCompleter:
    """Resolve grouped parameter values against one declarative schema."""

    def __init__(self, parts: Sequence[Mapping[str, Any]]) -> None:
        if not isinstance(parts, Sequence) or isinstance(parts, (str, bytes)):
            raise TypeError("parts must be a sequence")
        self._parts: list[dict[str, Any]] = []
        self._groups: dict[str, dict[str, Any]] = {}
        self._parts_order: dict[str, str] = {}

        for raw_part in parts:
            if not isinstance(raw_part, Mapping):
                raise TypeError("part must be a mapping")
            part = copy.deepcopy(dict(raw_part))
            part_key = str(part.get("key") or "").strip()
            if not part_key:
                raise ValueError("part key must not be empty")
            if part_key in self._parts_order:
                raise ValueError(f"duplicate part key: {part_key}")
            self._parts_order[part_key] = str(part.get("label") or part_key)
            groups = []
            for raw_group in part.get("groups") or ():
                if not isinstance(raw_group, Mapping):
                    raise TypeError("group must be a mapping")
                group = copy.deepcopy(dict(raw_group))
                group_key = str(group.get("key") or "").strip()
                if not group_key:
                    raise ValueError("group key must not be empty")
                if group_key in self._groups:
                    raise ValueError(f"duplicate group key: {group_key}")
                fields = []
                seen_fields: set[str] = set()
                for raw_field in group.get("fields") or ():
                    if not isinstance(raw_field, Mapping):
                        raise TypeError("field must be a mapping")
                    field = copy.deepcopy(dict(raw_field))
                    field_key = str(field.get("key") or "").strip()
                    if not field_key:
                        raise ValueError("field key must not be empty")
                    if field_key in seen_fields:
                        raise ValueError(
                            f"duplicate field {field_key!r} in group {group_key!r}"
                        )
                    seen_fields.add(field_key)
                    if "default" not in field:
                        raise ValueError(
                            f"field {group_key}.{field_key} requires default"
                        )
                    field_type = str(field.get("type") or "any")
                    if field_type not in _FIELD_TYPES:
                        raise ValueError(
                            f"unsupported field type {field_type!r} "
                            f"for {group_key}.{field_key}"
                        )
                    error = validate_parameter_value(field, field["default"])
                    if error:
                        raise ValueError(
                            f"invalid default for {group_key}.{field_key}: {error}"
                        )
                    fields.append(field)
                group["fields"] = fields
                groups.append(group)
                self._groups[group_key] = group
            part["groups"] = groups
            self._parts.append(part)

    @property
    def group_keys(self) -> tuple[str, ...]:
        return tuple(self._groups)

    def field(self, group_key: str, field_key: str) -> dict[str, Any] | None:
        group = self._groups.get(group_key)
        if group is None:
            return None
        for field in group["fields"]:
            if field["key"] == field_key:
                return field
        return None

    def defaults(self) -> dict[str, dict[str, Any]]:
        return {
            group_key: {
                field["key"]: copy.deepcopy(field["default"])
                for field in group["fields"]
            }
            for group_key, group in self._groups.items()
        }

    def complete(
        self,
        stored: Mapping[str, Mapping[str, Any]] | None,
        *,
        include_derived: bool = True,
    ) -> ParameterCompletion:
        """Merge stored values with defaults and report ignored/invalid values."""

        if stored is None:
            stored = {}
        if not isinstance(stored, Mapping):
            raise TypeError("stored parameters must be a mapping")
        values = self.defaults()
        filled: list[str] = []
        dropped: list[ParameterIssue] = []
        invalid: list[ParameterIssue] = []

        for group_key, group in self._groups.items():
            stored_group = stored.get(group_key)
            if stored_group is None:
                filled.extend(
                    f"{group_key}.{field['key']}"
                    for field in group["fields"]
                )
                continue
            if not isinstance(stored_group, Mapping):
                invalid.append(
                    ParameterIssue(
                        group_key,
                        "",
                        "invalid_group",
                        "stored group must be a mapping",
                        stored_group,
                    )
                )
                continue
            known = {field["key"]: field for field in group["fields"]}
            for field_key, raw in stored_group.items():
                field = known.get(str(field_key))
                if field is None:
                    dropped.append(
                        ParameterIssue(
                            group_key,
                            str(field_key),
                            "unknown_field",
                            "field is not declared by the schema",
                            raw,
                        )
                    )
                    continue
                if field.get("derived"):
                    dropped.append(
                        ParameterIssue(
                            group_key,
                            str(field_key),
                            "derived_field",
                            "derived field receives its live default",
                            raw,
                        )
                    )
                    continue
                ok, value = coerce_parameter_value(field, raw)
                if not ok:
                    invalid.append(
                        ParameterIssue(
                            group_key,
                            str(field_key),
                            "type_mismatch",
                            "value cannot be converted to the declared type",
                            raw,
                        )
                    )
                    continue
                error = validate_parameter_value(field, value)
                if error:
                    invalid.append(
                        ParameterIssue(
                            group_key,
                            str(field_key),
                            "out_of_range",
                            error,
                            raw,
                        )
                    )
                    continue
                values[group_key][field["key"]] = value
            for field in group["fields"]:
                if field["key"] not in stored_group:
                    filled.append(f"{group_key}.{field['key']}")

        for group_key in stored:
            if group_key not in self._groups:
                dropped.append(
                    ParameterIssue(
                        str(group_key),
                        "",
                        "unknown_group",
                        "group is not declared by the schema",
                        stored[group_key],
                    )
                )
        if not include_derived:
            derived_names = {
                f"{group_key}.{field['key']}"
                for group_key, group in self._groups.items()
                for field in group["fields"]
                if field.get("derived")
            }
            for group_key, group in self._groups.items():
                for field in group["fields"]:
                    if field.get("derived"):
                        values[group_key].pop(field["key"], None)
            filled = [name for name in filled if name not in derived_names]
        return ParameterCompletion(
            values=values,
            filled=tuple(filled),
            dropped=tuple(dropped),
            invalid=tuple(invalid),
        )

    def field_meta(self) -> dict[str, dict[str, Any]]:
        """Return page metadata in the established parts/groups/fields shape."""

        result: dict[str, dict[str, Any]] = {}
        for part in self._parts:
            groups = []
            for group in part["groups"]:
                meta_fields = []
                for field in group["fields"]:
                    item = {
                        "key": field["key"],
                        "type": field.get("type", "any"),
                        "label": field.get("label", field["key"]),
                        "editable": bool(field.get("editable", True)),
                    }
                    for key in (
                        "unit",
                        "min",
                        "max",
                        "step",
                        "precision",
                        "maxLength",
                        "options",
                        "choices",
                        "note",
                    ):
                        if field.get(key) is not None:
                            item[key] = copy.deepcopy(field[key])
                    if field.get("derived"):
                        item["derived"] = True
                    meta_fields.append(item)
                groups.append(
                    {
                        "groupKey": group["key"],
                        "groupLabel": group.get("label", group["key"]),
                        "groupColumns": int(group.get("columns", 1)),
                        "fields": meta_fields,
                    }
                )
            result[part["key"]] = {
                "label": part.get("label", part["key"]),
                "groups": groups,
            }
        return result

    @staticmethod
    def flatten(values: Mapping[str, Mapping[str, Any]]) -> dict[str, Any]:
        return {
            f"{group_key}.{field_key}": copy.deepcopy(value)
            for group_key, group in values.items()
            for field_key, value in group.items()
        }


__all__ = [
    "ParameterCompletion",
    "ParameterCompleter",
    "ParameterIssue",
    "coerce_parameter_value",
    "validate_parameter_value",
]
