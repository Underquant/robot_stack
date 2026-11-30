"""Declarative ROS endpoint profiles with QoS and freshness requirements."""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

from ..common import atomic_write_text
from .diagnostics import (
    RosGraphSnapshot,
    RosHealthReport,
    diagnose_ros,
)
from .qos import QOS_COMMAND, QosSpec, qos_for_name
from .waits import normalize_ros_name

ENDPOINT_PROFILE_SCHEMA_VERSION = 1


def _mapping_items(
    data: Mapping[str, Any],
    key: str,
    parser: Any,
) -> tuple[Any, ...]:
    raw = data.get(key)
    if raw is None:
        return ()
    if isinstance(raw, (str, bytes)) or not isinstance(raw, Sequence):
        raise ValueError(f"{key} must be a list")
    return tuple(parser(item) for item in raw)


def _optional_text(item: Mapping[str, Any], key: str) -> str:
    value = item.get(key)
    if value is None:
        return ""
    if not isinstance(value, str):
        raise ValueError(f"{key} must be a string")
    return value


def _required_flag(item: Mapping[str, Any]) -> bool:
    value = item.get("required", True)
    if not isinstance(value, bool):
        raise ValueError("required must be a boolean")
    return value


@dataclass(frozen=True)
class RosTopicBinding:
    name: str
    message_type: str = ""
    qos: QosSpec = QOS_COMMAND
    required: bool = True
    max_age_seconds: float | None = None

    def __post_init__(self) -> None:
        if not self.name.strip():
            raise ValueError("topic name must not be blank")
        object.__setattr__(self, "name", normalize_ros_name(self.name))
        if not isinstance(self.qos, QosSpec):
            raise ValueError("qos must be a QosSpec")
        if self.max_age_seconds is not None and (
            not math.isfinite(float(self.max_age_seconds))
            or self.max_age_seconds < 0
        ):
            raise ValueError("max_age_seconds must be finite and >= 0")


@dataclass(frozen=True)
class RosServiceBinding:
    name: str
    service_type: str = ""
    required: bool = True

    def __post_init__(self) -> None:
        if not self.name.strip():
            raise ValueError("service name must not be blank")
        object.__setattr__(self, "name", normalize_ros_name(self.name))


@dataclass(frozen=True)
class RosActionBinding:
    name: str
    action_type: str = ""
    required: bool = True

    def __post_init__(self) -> None:
        if not self.name.strip():
            raise ValueError("action name must not be blank")
        object.__setattr__(self, "name", normalize_ros_name(self.name))


@dataclass(frozen=True)
class RosEndpointProfile:
    name: str
    topics: tuple[RosTopicBinding, ...] = ()
    services: tuple[RosServiceBinding, ...] = ()
    actions: tuple[RosActionBinding, ...] = ()

    def __post_init__(self) -> None:
        if not self.name.strip():
            raise ValueError("profile name must not be blank")
        for items, label in (
            (self.topics, "topic"),
            (self.services, "service"),
            (self.actions, "action"),
        ):
            names = [normalize_ros_name(item.name) for item in items]
            if len(names) != len(set(names)):
                raise ValueError(f"duplicate {label} name in profile")

    @property
    def required_topics(self) -> tuple[str, ...]:
        return tuple(
            normalize_ros_name(item.name) for item in self.topics if item.required
        )

    @property
    def required_services(self) -> tuple[str, ...]:
        return tuple(
            normalize_ros_name(item.name) for item in self.services if item.required
        )

    @property
    def required_actions(self) -> tuple[str, ...]:
        return tuple(
            normalize_ros_name(item.name) for item in self.actions if item.required
        )

    @property
    def topic_max_ages(self) -> dict[str, float]:
        return {
            normalize_ros_name(item.name): float(item.max_age_seconds)
            for item in self.topics
            if item.max_age_seconds is not None
        }

    def diagnose(
        self,
        *,
        rclpy_ok: bool,
        node: Any = None,
        executor_alive: bool = True,
        topic_ages: Mapping[str, float] | None = None,
        snapshot: RosGraphSnapshot | None = None,
    ) -> RosHealthReport:
        return diagnose_ros(
            rclpy_ok=rclpy_ok,
            node=node,
            executor_alive=executor_alive,
            required_topics=self.required_topics,
            required_services=self.required_services,
            required_actions=self.required_actions,
            topic_ages=topic_ages,
            topic_max_ages=self.topic_max_ages,
            snapshot=snapshot,
        )

    def as_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "topics": [
                {
                    "name": normalize_ros_name(item.name),
                    "message_type": item.message_type,
                    "qos": item.qos.as_dict(),
                    "required": item.required,
                    "max_age_seconds": item.max_age_seconds,
                }
                for item in self.topics
            ],
            "services": [
                {
                    "name": normalize_ros_name(item.name),
                    "service_type": item.service_type,
                    "required": item.required,
                }
                for item in self.services
            ],
            "actions": [
                {
                    "name": normalize_ros_name(item.name),
                    "action_type": item.action_type,
                    "required": item.required,
                }
                for item in self.actions
            ],
        }

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> RosEndpointProfile:
        if not isinstance(data, Mapping):
            raise ValueError("profile entry must be a mapping")
        allowed = {"name", "topics", "services", "actions"}
        unknown = set(data).difference(allowed)
        if unknown:
            raise ValueError(
                "unknown profile field(s): " + ", ".join(sorted(map(str, unknown)))
            )

        def topic(item: Any) -> RosTopicBinding:
            if isinstance(item, str):
                return RosTopicBinding(item)
            if not isinstance(item, Mapping):
                raise ValueError("topic entry must be a string or mapping")
            allowed_topic = {
                "name",
                "message_type",
                "qos",
                "required",
                "max_age_seconds",
            }
            unknown_topic = set(item).difference(allowed_topic)
            if unknown_topic:
                raise ValueError(
                    "unknown topic field(s): "
                    + ", ".join(sorted(map(str, unknown_topic)))
                )
            qos_spec = QosSpec.from_mapping(item.get("qos", QOS_COMMAND))
            max_age = item.get("max_age_seconds")
            return RosTopicBinding(
                name=str(item.get("name") or ""),
                message_type=_optional_text(item, "message_type"),
                qos=qos_spec,
                required=_required_flag(item),
                max_age_seconds=(
                    None if max_age is None else float(max_age)
                ),
            )

        def service(item: Any) -> RosServiceBinding:
            if isinstance(item, str):
                return RosServiceBinding(item)
            if not isinstance(item, Mapping):
                raise ValueError("service entry must be a string or mapping")
            unknown_service = set(item).difference(
                {"name", "service_type", "required"}
            )
            if unknown_service:
                raise ValueError(
                    "unknown service field(s): "
                    + ", ".join(sorted(map(str, unknown_service)))
                )
            return RosServiceBinding(
                name=str(item.get("name") or ""),
                service_type=_optional_text(item, "service_type"),
                required=_required_flag(item),
            )

        def action(item: Any) -> RosActionBinding:
            if isinstance(item, str):
                return RosActionBinding(item)
            if not isinstance(item, Mapping):
                raise ValueError("action entry must be a string or mapping")
            unknown_action = set(item).difference(
                {"name", "action_type", "required"}
            )
            if unknown_action:
                raise ValueError(
                    "unknown action field(s): "
                    + ", ".join(sorted(map(str, unknown_action)))
                )
            return RosActionBinding(
                name=str(item.get("name") or ""),
                action_type=_optional_text(item, "action_type"),
                required=_required_flag(item),
            )

        return cls(
            name=str(data.get("name") or ""),
            topics=_mapping_items(data, "topics", topic),
            services=_mapping_items(data, "services", service),
            actions=_mapping_items(data, "actions", action),
        )


def parse_endpoint_profiles(source: Mapping[str, Any] | str | bytes) -> tuple[RosEndpointProfile, ...]:
    """Parse one profile or a ``profiles`` list from YAML/JSON text."""

    if isinstance(source, Mapping):
        data: Any = source
    else:
        try:
            data = yaml.safe_load(source)
        except (UnicodeError, yaml.YAMLError) as exc:
            raise ValueError(f"invalid endpoint profile YAML: {exc}") from exc
    if not isinstance(data, Mapping):
        raise ValueError("endpoint profile root must be a mapping")
    raw_profiles = data.get("profiles")
    if raw_profiles is None:
        unknown = set(data).difference({"name", "topics", "services", "actions"})
        if unknown:
            raise ValueError(
                "unknown endpoint profile field(s): "
                + ", ".join(sorted(map(str, unknown)))
            )
        raw_profiles = [data]
    else:
        unknown = set(data).difference({"schema_version", "profiles"})
        if unknown:
            raise ValueError(
                "unknown endpoint document field(s): "
                + ", ".join(sorted(map(str, unknown)))
            )
        schema = data.get("schema_version", ENDPOINT_PROFILE_SCHEMA_VERSION)
        if schema != ENDPOINT_PROFILE_SCHEMA_VERSION:
            raise ValueError(
                f"unsupported endpoint profile schema_version: {schema!r}"
            )
    if not isinstance(raw_profiles, Sequence) or isinstance(
        raw_profiles, (str, bytes)
    ):
        raise ValueError("profiles must be a list")
    if not raw_profiles:
        raise ValueError("profiles must not be empty")
    profiles: list[RosEndpointProfile] = []
    for index, item in enumerate(raw_profiles):
        if not isinstance(item, Mapping):
            raise ValueError(f"profile entry {index} must be a mapping")
        profiles.append(RosEndpointProfile.from_mapping(item))
    names = [profile.name for profile in profiles]
    if len(names) != len(set(names)):
        raise ValueError("duplicate profile name")
    return tuple(profiles)


def load_endpoint_profiles(
    path: str | Path,
) -> tuple[RosEndpointProfile, ...]:
    source = Path(path).read_text(encoding="utf-8")
    return parse_endpoint_profiles(source)


def write_endpoint_profiles(
    profiles: Iterable[RosEndpointProfile],
    path: str | Path,
) -> None:
    values = tuple(profiles)
    if not values:
        raise ValueError("profiles must not be empty")
    if not all(isinstance(profile, RosEndpointProfile) for profile in values):
        raise ValueError("profiles must contain RosEndpointProfile values")
    payload = {
        "schema_version": ENDPOINT_PROFILE_SCHEMA_VERSION,
        "profiles": [profile.as_dict() for profile in values],
    }
    text = yaml.safe_dump(payload, allow_unicode=True, sort_keys=False)
    atomic_write_text(str(path), text)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "path",
        help="YAML/JSON file containing endpoint profiles; use '-' for stdin",
    )
    args = parser.parse_args(argv)
    try:
        profiles = (
            parse_endpoint_profiles(sys.stdin.read())
            if args.path == "-"
            else load_endpoint_profiles(args.path)
        )
    except (OSError, ValueError) as exc:
        print(str(exc), file=sys.stderr)
        return 1
    print(
        json.dumps(
            {"profiles": [profile.as_dict() for profile in profiles]},
            ensure_ascii=False,
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())


__all__ = [
    "ENDPOINT_PROFILE_SCHEMA_VERSION",
    "RosActionBinding",
    "RosEndpointProfile",
    "RosServiceBinding",
    "RosTopicBinding",
    "load_endpoint_profiles",
    "main",
    "parse_endpoint_profiles",
    "write_endpoint_profiles",
]
