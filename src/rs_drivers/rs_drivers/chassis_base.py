"""底盘抽象：不同产品实现 ChassisBackend 并 @register 即可，节点逻辑不变。"""
from abc import ABC, abstractmethod
from dataclasses import dataclass


@dataclass
class WheelFeedback:
    left_rad_s: float = 0.0
    right_rad_s: float = 0.0
    battery_percent: float = 100.0
    battery_voltage: float = 24.0
    estop: bool = False
    fault: bool = False
    error_code: int = 0


class ChassisBackend(ABC):
    def __init__(self, params: dict):
        self.p = params

    @abstractmethod
    def open(self) -> None: ...

    @abstractmethod
    def write_wheel_speed(self, left_rad_s: float, right_rad_s: float) -> None: ...

    @abstractmethod
    def read(self) -> WheelFeedback: ...

    def close(self) -> None:
        pass


_REGISTRY = {}


def register(name):
    def deco(cls):
        _REGISTRY[name] = cls
        return cls
    return deco


def create(name: str, params: dict) -> ChassisBackend:
    if name not in _REGISTRY:
        raise ValueError(f'unknown chassis backend {name}, available: {list(_REGISTRY)}')
    return _REGISTRY[name](params)
