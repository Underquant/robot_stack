"""缓存模块 - 提供 LRU 缓存实现"""

import threading
import time
from typing import Dict, Any, Optional
from collections import OrderedDict


class LRUCache:
    """简单的 LRU 缓存实现（线程安全）"""

    def __init__(self, maxsize: int = 128):
        self.cache = OrderedDict()
        self.maxsize = maxsize
        self.lock = threading.Lock()
        self.hits = 0
        self.misses = 0

    def get(self, key: str) -> Optional[Any]:
        """获取缓存值（带 TTL 过期检查）"""
        with self.lock:
            if key in self.cache:
                if self.cache[key]['expires'] < time.time():
                    del self.cache[key]
                    self.misses += 1
                    return None
                self.hits += 1
                self.cache.move_to_end(key)
                return self.cache[key]['value']
            self.misses += 1
            return None

    def set(self, key: str, value: Any, ttl: float = 5.0):
        """设置缓存值"""
        with self.lock:
            if key in self.cache:
                self.cache.move_to_end(key)
            else:
                if len(self.cache) >= self.maxsize:
                    self.cache.popitem(last=False)

            self.cache[key] = {
                'value': value,
                'expires': time.time() + ttl
            }

    def invalidate(self, key: str):
        """使缓存失效"""
        with self.lock:
            if key in self.cache:
                del self.cache[key]

    def clear(self):
        """清空缓存"""
        with self.lock:
            self.cache.clear()

    def delete_by_prefix(self, prefix: str):
        """删除指定前缀的缓存项"""
        with self.lock:
            keys_to_delete = [k for k in self.cache if k.startswith(prefix)]
            for k in keys_to_delete:
                del self.cache[k]

    def get_stats(self) -> Dict[str, Any]:
        """获取缓存统计"""
        with self.lock:
            total = self.hits + self.misses
            hit_rate = self.hits / total if total > 0 else 0
            return {
                'size': len(self.cache),
                'hits': self.hits,
                'misses': self.misses,
                'hit_rate': hit_rate
            }