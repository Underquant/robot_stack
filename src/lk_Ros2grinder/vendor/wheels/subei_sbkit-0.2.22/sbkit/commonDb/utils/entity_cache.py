"""Entity query cache lifecycle."""

import logging
from typing import Any

from .cache import LRUCache

logger = logging.getLogger(__name__)


class EntityCacheMixin:
    def _init_entity_cache(self) -> None:
        self._cache = LRUCache(maxsize=256)
        self._cache_enabled = True
        self._cache_ttl = 2.0

    def _invalidate_table_cache(self, table_name: str) -> None:
        self._cache.delete_by_prefix(f"find_by_id:{table_name}:")
        logger.debug(f"表 {table_name} 缓存已失效")

    def clear_cache(self) -> None:
        self._cache.clear()

    def get_cache_stats(self) -> dict[str, Any]:
        return self._cache.get_stats()

    def enable_cache(self, enabled: bool = True) -> None:
        self._cache_enabled = enabled
