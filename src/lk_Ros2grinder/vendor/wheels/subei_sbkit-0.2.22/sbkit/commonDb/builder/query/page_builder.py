"""分页构建器 — 封装分页查询逻辑，支持 Take/Skip 和 Page/PageSize 两种方式"""

from typing import Dict, Any, Optional, List, Tuple


class PageBuilder:
    def __init__(self):
        self._page = None
        self._page_size = None
        self._limit = None
        self._offset = None
        self._total = None
        self._total_pages = None

    @property
    def page(self) -> Optional[int]:
        return self._page

    @property
    def page_size(self) -> Optional[int]:
        return self._page_size

    @property
    def limit(self) -> Optional[int]:
        return self._limit

    @property
    def offset(self) -> Optional[int]:
        return self._offset

    @property
    def total(self) -> Optional[int]:
        return self._total

    @property
    def total_pages(self) -> Optional[int]:
        return self._total_pages

    def Take(self, limit: int) -> 'PageBuilder':
        self._limit = limit
        return self

    def Skip(self, offset: int) -> 'PageBuilder':
        self._offset = offset
        return self

    def Page(self, page: int, page_size: int) -> 'PageBuilder':
        self._page = page
        self._page_size = page_size
        self._limit = page_size
        if page > 0:
            self._offset = (page - 1) * page_size
        else:
            self._offset = 0
        return self

    def build_pagination_sql(self, sql: str, values: list) -> Tuple[str, list]:
        if self._limit is not None:
            sql += " LIMIT ?"
            values.append(self._limit)

        if self._offset is not None:
            sql += " OFFSET ?"
            values.append(self._offset)

        return sql, values

    def set_total(self, total: int):
        self._total = total
        if self._page_size and self._page_size > 0:
            self._total_pages = (total + self._page_size - 1) // self._page_size
        else:
            self._total_pages = 0

    def reset(self):
        self._page = None
        self._page_size = None
        self._limit = None
        self._offset = None
        self._total = None
        self._total_pages = None

    def has_pagination(self) -> bool:
        return self._limit is not None or self._offset is not None

    def to_dict(self) -> Dict[str, Any]:
        return {
            'page': self._page,
            'page_size': self._page_size,
            'limit': self._limit,
            'offset': self._offset,
            'total': self._total,
            'total_pages': self._total_pages,
        }
