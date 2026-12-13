"""Anemometer driver interface: an async iterator of Samples. Register drivers in DRIVERS by name."""

from __future__ import annotations

from collections.abc import AsyncIterator, Callable
from typing import Protocol

from ..filters import Sample


class Driver(Protocol):
    def samples(self) -> AsyncIterator[Sample]: ...


DRIVERS: dict[str, Callable[..., Driver]] = {}


def register(name: str):
    def deco(cls):
        DRIVERS[name] = cls
        return cls

    return deco


def make(cfg: dict) -> Driver:
    cfg = dict(cfg)
    kind = cfg.pop("type")
    # import for registration side effects
    from . import modbus_ultrasonic, nmea_mwv, replay, udp_json  # noqa: F401

    if kind not in DRIVERS:
        raise ValueError(f"unknown driver {kind!r}; have {sorted(DRIVERS)}")
    return DRIVERS[kind](**cfg)
