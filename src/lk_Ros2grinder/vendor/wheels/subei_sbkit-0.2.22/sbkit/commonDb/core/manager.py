"""Database connection lifecycle and entity registry."""

import logging
import os
import sqlite3
import threading
from typing import Dict

from ..instrumentation import DATABASE_METRICS, TimedConnection
from ...common.config.config_utils import get_config_path, get_project_root
from .schema_manager import DatabaseSchema

logger = logging.getLogger(__name__)

_DEFAULT_DATA_DIR = get_config_path(
    "dir_data",
    os.path.join(get_project_root(), "data"),
)
_DEFAULT_DB_PATH = os.path.join(_DEFAULT_DATA_DIR, "robot.db")


class DatabaseManager:
    _instances: Dict[str, "DatabaseManager"] = {}
    _instances_lock = threading.Lock()
    _entity_classes = None
    _extra_entities = []

    @classmethod
    def register_entities(cls, *entity_classes) -> None:
        """Register application entities before the first database instance."""

        for entity_class in entity_classes:
            if not getattr(entity_class, "_table_name", None):
                raise ValueError(
                    f"{getattr(entity_class, '__name__', entity_class)!r} "
                    "is not a table entity"
                )
            if entity_class not in cls._extra_entities:
                cls._extra_entities.append(entity_class)
            if cls._entity_classes is not None and entity_class not in cls._entity_classes:
                cls._entity_classes.append(entity_class)

    @staticmethod
    def _scan_entity_classes():
        if DatabaseManager._entity_classes is not None:
            return DatabaseManager._entity_classes
        from ..entities import COMMON_ENTITIES

        entity_classes = list(COMMON_ENTITIES)
        for entity_class in entity_classes:
            logger.info(
                f"[Database] 注册默认实体: {entity_class.__name__} "
                f"-> {entity_class._table_name}"
            )
        for entity_class in DatabaseManager._extra_entities:
            if entity_class not in entity_classes:
                entity_classes.append(entity_class)
                logger.info(
                    f"[Database] 注册业务实体: {entity_class.__name__} "
                    f"-> {entity_class._table_name}"
                )
        DatabaseManager._entity_classes = entity_classes
        return entity_classes

    def __new__(cls, db_path: str = None):
        if db_path is None:
            db_path = cls._get_default_db_path_static()
        with cls._instances_lock:
            if db_path not in cls._instances:
                instance = super().__new__(cls)
                instance.db_path = db_path
                instance._ensure_directory()
                instance.conn = None
                instance.db_lock = threading.RLock()
                instance.entity_classes = cls._scan_entity_classes()
                instance._connect()
                instance.schema = DatabaseSchema(
                    instance.conn,
                    instance.db_lock,
                    instance.entity_classes,
                )
                logger.info(f"[Database] 数据库路径: {instance.db_path}")
                instance.schema.auto_migrate()
                instance.schema.create_indexes()
                cls._instances[db_path] = instance
        return cls._instances[db_path]

    @staticmethod
    def _get_default_db_path_static() -> str:
        return _DEFAULT_DB_PATH

    @staticmethod
    def get_data_dir() -> str:
        return _DEFAULT_DATA_DIR

    @staticmethod
    def get_instance(db_path: str) -> "DatabaseManager":
        return DatabaseManager(db_path)

    @classmethod
    def close_all(cls) -> None:
        """Close cached database connections before restore or process exit."""

        with cls._instances_lock:
            for instance in cls._instances.values():
                try:
                    if instance.conn is not None:
                        instance.conn.close()
                except sqlite3.Error:
                    pass
                instance.conn = None
            cls._instances.clear()

        from ..utils import entity_utils as _entity_utils

        with _entity_utils._db_instances_lock:
            _entity_utils._db_instances.clear()
        EntityUtils = _entity_utils.EntityUtils
        with EntityUtils._instances_lock:
            EntityUtils._instances.clear()

    def __init__(self, db_path: str = None):
        pass

    def _ensure_directory(self) -> None:
        directory = os.path.dirname(self.db_path)
        if directory and not os.path.exists(directory):
            os.makedirs(directory, exist_ok=True)

    def _connect(self) -> None:
        try:
            busy_timeout_ms = max(
                0,
                int(os.environ.get("ROBOT_DB_BUSY_TIMEOUT_MS", "5000")),
            )
            self.conn = sqlite3.connect(
                self.db_path,
                timeout=busy_timeout_ms / 1000.0,
                check_same_thread=False,
                factory=TimedConnection,
            )
            self.conn.row_factory = sqlite3.Row
            cursor = self.conn.cursor()
            try:
                cursor.execute(f"PRAGMA busy_timeout={busy_timeout_ms}")
                journal_mode = os.environ.get(
                    "ROBOT_DB_JOURNAL_MODE",
                    "WAL",
                ).strip().upper()
                if journal_mode in {"WAL", "DELETE", "TRUNCATE", "PERSIST", "MEMORY"}:
                    cursor.execute(f"PRAGMA journal_mode={journal_mode}")
                cursor.execute("PRAGMA synchronous=NORMAL")
            finally:
                cursor.close()
        except sqlite3.Error as exc:
            raise RuntimeError(f"Failed to connect to database: {exc}") from exc

    @staticmethod
    def metrics_snapshot():
        return DATABASE_METRICS.snapshot()

    def close(self) -> None:
        with self.db_lock:
            if self.conn:
                self.conn.close()
                self.conn = None

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()


__all__ = ["DatabaseManager"]
