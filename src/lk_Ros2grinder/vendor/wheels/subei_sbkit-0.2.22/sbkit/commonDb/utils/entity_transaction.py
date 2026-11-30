"""Entity write transaction and nested savepoint support."""

import threading
from contextlib import contextmanager


class EntityTransactionMixin:
    def _init_transaction_state(self) -> None:
        self._transaction_local = threading.local()

    def _commit_if_needed(self) -> None:
        if int(getattr(self._transaction_local, "depth", 0)) == 0:
            self._conn.commit()

    def _rollback_if_needed(self) -> None:
        if int(getattr(self._transaction_local, "depth", 0)) == 0:
            self._conn.rollback()

    @contextmanager
    def transaction(self, *, immediate: bool = False):
        """Run multiple writes atomically, with nested savepoint support."""

        with self.db_lock:
            depth = int(getattr(self._transaction_local, "depth", 0))
            savepoint = f"sbkit_sp_{depth}"
            cursor = self._conn.cursor()
            try:
                if depth == 0:
                    cursor.execute("BEGIN IMMEDIATE" if immediate else "BEGIN")
                else:
                    cursor.execute(f"SAVEPOINT {savepoint}")
                self._transaction_local.depth = depth + 1
                try:
                    yield cursor
                except BaseException:
                    if depth == 0:
                        self._conn.rollback()
                    else:
                        cursor.execute(f"ROLLBACK TO SAVEPOINT {savepoint}")
                        cursor.execute(f"RELEASE SAVEPOINT {savepoint}")
                    raise
                else:
                    if depth == 0:
                        self._conn.commit()
                    else:
                        cursor.execute(f"RELEASE SAVEPOINT {savepoint}")
                finally:
                    self._transaction_local.depth = depth
            finally:
                cursor.close()
