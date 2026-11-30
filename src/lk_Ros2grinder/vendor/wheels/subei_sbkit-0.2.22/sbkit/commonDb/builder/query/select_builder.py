"""SELECT 构建器 — 封装 SELECT 字段的构建逻辑，支持普通字段、聚合函数、别名等"""

from typing import Type, Dict, Any, Optional, List, Callable, Union

from .._base import BaseBuilder
from ..where_builder import FakeEntity, ColumnProxy
from .sql_func import SqlFuncResult


class SelectBuilder(BaseBuilder):
    def __init__(self, entity_class: Type = None, columns: Dict[str, dict] = None):
        super().__init__(entity_class)
        self._columns = columns or {}
        self._select_fields = []  # List[str | SqlFuncResult]
        self._distinct = False

    @property
    def select_fields(self) -> List[str]:
        return self._select_fields

    @property
    def distinct(self) -> bool:
        return self._distinct

    def Select(self, *field_exprs: Callable) -> 'SelectBuilder':
        """添加 SELECT 字段

        支持多种模式:

        1. 链式单字段:
            .Select(lambda e: e.username)
            .Select(lambda e: e.id)

        2. 字典模式（推荐 — 带别名 + SqlFunc）:
            .Select(lambda e: {
                'cnt': SqlFunc.AggregateCount(e.id),
                'name': e.username,
            })

        3. 聚合函数专用方法（见 SelectCount/SelectSum 等）
        """
        for expr in field_exprs:
            if callable(expr):
                if self._entity_class:
                    fake_entity = FakeEntity(self._entity_class)
                    try:
                        result = expr(fake_entity)
                    except Exception:
                        continue

                    # ── 字典模式: {'alias': ColumnProxy/SqlFuncResult/str} ──
                    if isinstance(result, dict):
                        for alias, value in result.items():
                            self._add_select_item(value, alias)
                        continue

                    # ── SqlFuncResult: 独立函数结果 ──
                    if isinstance(result, SqlFuncResult):
                        self._select_fields.append(result)
                        continue

                    # ── ColumnProxy: 单字段 ──
                    if isinstance(result, ColumnProxy):
                        self._select_fields.append(result._field_name)
                        continue

                    # ── 字符串: 直接使用 ──
                    if isinstance(result, str):
                        self._select_fields.append(result)
                        continue
            else:
                # 非 callable: 直接当字符串处理
                self._select_fields.append(str(expr))

        return self

    def _add_select_item(self, value, alias: str):
        """将 Select 值添加到字段列表，带别名

        注意: alias 来自代码层（Lambda dict key），非用户输入；但仍做基本校验
        防止意外注入（只允许字母、数字、下划线）。
        """
        if not alias or not all(c.isalnum() or c == '_' for c in alias):
            raise ValueError(f"非法的 SQL 别名: {alias!r}")
        if isinstance(value, SqlFuncResult):
            # SqlFuncResult 本身可能有 alias，但 dict key 优先作为 alias
            value.alias = alias
            self._select_fields.append(value)
        elif isinstance(value, str):
            col_name = self._get_column_name(value)
            self._select_fields.append(f"{col_name} AS {alias}")
        elif hasattr(value, '_field_name'):  # ColumnProxy
            col_name = self._get_column_name(value._field_name)
            self._select_fields.append(f"{col_name} AS {alias}")
        else:
            self._select_fields.append(f"{str(value)} AS {alias}")

    def SelectAll(self) -> 'SelectBuilder':
        self._select_fields = []
        return self

    def SelectDistinct(self) -> 'SelectBuilder':
        self._distinct = True
        return self

    def SelectColumns(self, *columns) -> 'SelectBuilder':
        for col in columns:
            if col in self._columns:
                self._select_fields.append(self._columns[col]['column_name'])
            else:
                self._select_fields.append(col)
        return self

    def SelectCount(self, field_expr: Callable = None, alias: str = None) -> 'SelectBuilder':
        if field_expr:
            field_name = self._resolve_field(field_expr)
            if field_name:
                col_name = self._get_column_name(field_name)
                expr = f"COUNT({col_name})"
            else:
                expr = "COUNT(*)"
        else:
            expr = "COUNT(*)"

        if alias:
            expr += f" AS {alias}"
        self._select_fields.append(expr)
        return self

    def SelectSum(self, field_expr: Callable, alias: str = None) -> 'SelectBuilder':
        field_name = self._resolve_field(field_expr)
        if field_name:
            col_name = self._get_column_name(field_name)
            expr = f"SUM({col_name})"
            if alias:
                expr += f" AS {alias}"
            self._select_fields.append(expr)
        return self

    def SelectMax(self, field_expr: Callable, alias: str = None) -> 'SelectBuilder':
        field_name = self._resolve_field(field_expr)
        if field_name:
            col_name = self._get_column_name(field_name)
            expr = f"MAX({col_name})"
            if alias:
                expr += f" AS {alias}"
            self._select_fields.append(expr)
        return self

    def SelectMin(self, field_expr: Callable, alias: str = None) -> 'SelectBuilder':
        field_name = self._resolve_field(field_expr)
        if field_name:
            col_name = self._get_column_name(field_name)
            expr = f"MIN({col_name})"
            if alias:
                expr += f" AS {alias}"
            self._select_fields.append(expr)
        return self

    def SelectAvg(self, field_expr: Callable, alias: str = None) -> 'SelectBuilder':
        field_name = self._resolve_field(field_expr)
        if field_name:
            col_name = self._get_column_name(field_name)
            expr = f"AVG({col_name})"
            if alias:
                expr += f" AS {alias}"
            self._select_fields.append(expr)
        return self

    def build_select_sql(self, table_name: str) -> str:
        if self._distinct:
            sql = "SELECT DISTINCT "
        else:
            sql = "SELECT "

        if self._select_fields:
            selected_cols = []
            for f in self._select_fields:
                if isinstance(f, SqlFuncResult):
                    selected_cols.append(f.render())
                elif f in self._columns:
                    selected_cols.append(self._columns[f]['column_name'])
                else:
                    selected_cols.append(f)
            sql += ", ".join(selected_cols)
        else:
            sql += "*"

        sql += f" FROM {table_name}"
        return sql

    def reset(self):
        self._select_fields = []
        self._distinct = False

    def has_select_fields(self) -> bool:
        return len(self._select_fields) > 0
