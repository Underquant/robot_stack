"""ID生成器 - 提供多种ID生成策略"""

import uuid
import time
import threading

class IdGenerator:
    """ID生成器 - 支持多种策略"""

    _snowflake_epoch = 1704067200000
    _snowflake_worker_id = 0
    _snowflake_sequence = 0
    _snowflake_lock = threading.Lock()

    @staticmethod
    def uuid() -> str:
        return uuid.uuid4().hex

    @staticmethod
    def uuid_with_dashes() -> str:
        return str(uuid.uuid4())

    @staticmethod
    def snowflake() -> int:
        with IdGenerator._snowflake_lock:
            timestamp = int(time.time() * 1000) - IdGenerator._snowflake_epoch
            if timestamp < 0:
                raise ValueError("时钟回拨")

            IdGenerator._snowflake_sequence = (IdGenerator._snowflake_sequence + 1) & 4095
            if IdGenerator._snowflake_sequence == 0:
                while int(time.time() * 1000) - IdGenerator._snowflake_epoch == timestamp:
                    time.sleep(0.001)
                timestamp = int(time.time() * 1000) - IdGenerator._snowflake_epoch

            return (timestamp << 22) | (0 << 17) | (IdGenerator._snowflake_worker_id << 12) | IdGenerator._snowflake_sequence

    @staticmethod
    def timestamp() -> int:
        return int(time.time() * 1000)

    @staticmethod
    def timestamp_nano() -> int:
        return int(time.time() * 1_000_000_000)

    @staticmethod
    def short_id(length: int = 8) -> str:
        import random
        chars = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789'
        return ''.join(random.choice(chars) for _ in range(length))

    @staticmethod
    def set_worker_id(worker_id: int):
        if 0 <= worker_id <= 31:
            IdGenerator._snowflake_worker_id = worker_id
        else:
            raise ValueError("worker_id 必须在 0-31 范围内")


def generate_id(strategy: str = 'uuid') -> str | int:
    strategies = {
        'uuid': IdGenerator.uuid,
        'uuid_dash': IdGenerator.uuid_with_dashes,
        'snowflake': IdGenerator.snowflake,
        'timestamp': IdGenerator.timestamp,
        'timestamp_nano': IdGenerator.timestamp_nano,
        'short': IdGenerator.short_id,
    }

    if strategy in strategies:
        return strategies[strategy]()
    raise ValueError(f"不支持的ID生成策略: {strategy}")