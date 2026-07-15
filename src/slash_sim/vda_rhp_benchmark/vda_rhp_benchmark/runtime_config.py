"""Resolve immutable benchmark runtime configuration from install or source."""

import hashlib
from pathlib import Path
from types import MappingProxyType
from typing import Callable, Mapping, Optional

import yaml


PACKAGE_NAME = "vda_rhp_benchmark"
ALLOWED_CONFIG_NAMES = frozenset({"bag_topics.yaml", "rosbag_qos.yaml"})


def _source_config_path(name: str) -> Path:
    return Path(__file__).resolve().parents[1] / "config" / name


def _absolute_path(value: object, field_name: str) -> Path:
    path = Path(value).expanduser()
    if not path.is_absolute():
        raise ValueError("{} must be absolute".format(field_name))
    return path.resolve()


def _registered_share_path(
    share_resolver: Optional[Callable[[str], str]],
) -> Optional[Path]:
    if share_resolver is None:
        try:
            from ament_index_python.packages import (
                PackageNotFoundError,
                get_package_share_directory,
            )
        except ImportError:
            return None
        share_resolver = get_package_share_directory
    else:
        try:
            from ament_index_python.packages import PackageNotFoundError
        except ImportError:
            return _absolute_path(
                share_resolver(PACKAGE_NAME), "ament package share"
            )
    try:
        return _absolute_path(
            share_resolver(PACKAGE_NAME), "ament package share"
        )
    except PackageNotFoundError:
        return None


def resolve_config_path(
    name: str,
    share_resolver: Optional[Callable[[str], str]] = None,
) -> Path:
    """Return one allowed regular config file without CWD-dependent lookup."""
    if not isinstance(name, str):
        raise TypeError("config name must be a string")
    if name not in ALLOWED_CONFIG_NAMES:
        raise ValueError("config name is unsafe or unknown: {!r}".format(name))

    registered_share = _registered_share_path(share_resolver)
    candidate = (
        registered_share / "config" / name
        if registered_share is not None
        else _source_config_path(name)
    ).resolve()
    if not candidate.is_file():
        raise FileNotFoundError("benchmark config is unavailable: {}".format(candidate))
    return candidate


def load_method_topic_profile(
    method: str,
    share_resolver: Optional[Callable[[str], str]] = None,
    config_path: Optional[Path] = None,
    expected_sha256: Optional[str] = None,
) -> Mapping[str, str]:
    """Load one ordered, typed method evidence profile from bag_topics.yaml."""
    if not isinstance(method, str) or not method:
        raise ValueError("unknown benchmark method profile")
    if config_path is not None and share_resolver is not None:
        raise ValueError("bag topic config accepts only one path resolution source")
    path = (
        _absolute_path(config_path, "bag topic config path")
        if config_path is not None
        else resolve_config_path("bag_topics.yaml", share_resolver=share_resolver)
    )
    if not path.is_file():
        raise FileNotFoundError("bag topic config is unavailable: {}".format(path))
    try:
        contents = path.read_bytes()
        digest = hashlib.sha256(contents).hexdigest()
        if expected_sha256 is not None:
            if not isinstance(expected_sha256, str) or len(expected_sha256) != 64:
                raise ValueError("expected bag topic config SHA256 is invalid")
            if digest != expected_sha256:
                raise ValueError("bag topic config changed while binding")
        data = yaml.safe_load(contents.decode("utf-8"))
    except (OSError, UnicodeDecodeError, yaml.YAMLError) as error:
        raise ValueError("bag topic config is invalid: {}".format(error))
    if not isinstance(data, Mapping):
        raise ValueError("bag topic config must be a mapping")
    methods = data.get("methods")
    version = data.get("version")
    if (
        not isinstance(version, int)
        or isinstance(version, bool)
        or version != 1
        or not isinstance(methods, Mapping)
    ):
        raise ValueError("bag topic config must contain version 1 method profiles")
    profile = methods.get(method)
    if not isinstance(profile, Mapping) or not profile:
        raise ValueError("unknown benchmark method profile: {}".format(method))
    resolved = {}
    for topic, type_name in profile.items():
        if (
            not isinstance(topic, str)
            or not topic.startswith("/")
            or topic == "/"
            or not isinstance(type_name, str)
            or "/msg/" not in type_name
        ):
            raise ValueError("bag topic config contains an invalid topic contract")
        resolved[topic] = type_name
    return MappingProxyType(resolved)


__all__ = (
    "ALLOWED_CONFIG_NAMES",
    "load_method_topic_profile",
    "resolve_config_path",
)
