"""Public entity CRUD facade composed from focused persistence layers."""

import threading
from typing import Any, Dict

from .entity_cache import EntityCacheMixin
from .entity_query import EntityQueryMixin
from .entity_transaction import EntityTransactionMixin
from .entity_write import EntityWriteMixin


class EntityUtils(
    EntityCacheMixin,
    EntityTransactionMixin,
    EntityWriteMixin,
    EntityQueryMixin,
):
    _instances: Dict[str, "EntityUtils"] = {}
    _instances_lock = threading.Lock()

    def __new__(cls, conn=None, db_lock=None, db_path: str = None):
        key = db_path if db_path else "default"
        with cls._instances_lock:
            if key not in cls._instances:
                instance = super().__new__(cls)
                instance._conn = conn
                instance._db_lock = db_lock
                instance._db_path = db_path
                instance._initialized = False
                cls._instances[key] = instance
        return cls._instances[key]

    def __init__(self, conn=None, db_lock=None, db_path: str = None):
        if self._initialized:
            return
        self._initialized = True

        if conn is None:
            from ..core.manager import DatabaseManager

            db_manager = DatabaseManager(self._db_path)
            conn = db_manager.conn
            db_lock = db_manager.db_lock

        self._conn = conn
        self._db_lock = db_lock
        self._init_entity_cache()
        self._init_transaction_state()

    @property
    def conn(self):
        return self._conn

    @property
    def db_lock(self):
        return self._db_lock

    def _get_entity_columns(self, entity_class: type) -> dict[str, dict]:
        from ..core.base import get_entity_columns

        return get_entity_columns(entity_class)

    def Insertable(self, data, entity_class: type = None):
        from ..builder.command.insertable import InsertableBuilder

        return InsertableBuilder(data, entity_class, db_instance=self)

    def Updateable(self, data, entity_class: type = None):
        from ..builder.command.updateable import UpdateableBuilder

        return UpdateableBuilder(data, entity_class, db_instance=self)

    def Deleteable(self, entity_class: type = None):
        from ..builder.command.deleteable import DeleteableBuilder

        return DeleteableBuilder(entity_class, db_instance=self)

    def Queryable(self, entity_class: type):
        from ..builder.query.query_builder import Queryable

        return Queryable(entity_class, db_instance=self)


def get_entity_utils(conn=None, db_path: str = None) -> EntityUtils:
    return EntityUtils(conn, db_path=db_path)


_db_instances: Dict[str, EntityUtils] = {}
_db_instances_lock = threading.Lock()


def db(db_path: str = None) -> EntityUtils:
    if db_path is None:
        from ..core.manager import DatabaseManager

        db_path = DatabaseManager._get_default_db_path_static()

    with _db_instances_lock:
        if db_path not in _db_instances:
            _db_instances[db_path] = get_entity_utils(db_path=db_path)
        return _db_instances[db_path]


__all__ = ["EntityUtils", "db", "get_entity_utils"]
