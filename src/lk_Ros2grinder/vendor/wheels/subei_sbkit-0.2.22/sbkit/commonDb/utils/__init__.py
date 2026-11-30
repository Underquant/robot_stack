"""工具模块 — 缓存、序列化、实体工具类"""

from .cache import LRUCache
from .serializer import serialize_value, deserialize_value, row_to_entity
from .entity_utils import EntityUtils, get_entity_utils, db

# Unambiguous public factory for code that used to write ``from sbkit import commonDb``.
# ``sbkit.commonDb`` is a package; ``sbkit.commonDb.get_db()`` is the database instance.
get_db = db

__all__ = [
    'LRUCache',
    'serialize_value',
    'deserialize_value',
    'row_to_entity',
    'EntityUtils',
    'get_entity_utils',
    'get_db',
    'db',
]
