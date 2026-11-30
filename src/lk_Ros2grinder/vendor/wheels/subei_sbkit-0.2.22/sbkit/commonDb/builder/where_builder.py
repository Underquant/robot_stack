"""条件构建器 — ColumnProxy / FakeEntity / WhereBuilder"""

from typing import Type, Dict, Any, Optional, List, Callable, Union, Tuple

from ._base import BaseBuilder


class ColumnProxy:
    """列代理 — 拦截比较操作，返回 (字段名, (操作符, 值)) 元组

    供 FakeEntity 使用，让 Lambda 条件能被解析为 SQL 表达式。
    """
    def __init__(self, field_name: str):
        self._field_name = field_name

    def _result(self, op: str, value: Any) -> tuple:
        return (self._field_name, (op, value))

    def __eq__(self, other):  # == 或 is None
        return self._result('eq', other)
    def __ne__(self, other):  # != 或 is not None
        return self._result('ne', other)
    def __gt__(self, other):  # >
        return self._result('gt', other)
    def __ge__(self, other):  # >=
        return self._result('ge', other)
    def __lt__(self, other):  # <
        return self._result('lt', other)
    def __le__(self, other):  # <=
        return self._result('le', other)

    # 支持模糊查询: .Where(lambda e: e.username.like('%admin%'))
    def like(self, pattern: str):
        return self._result('like', pattern)

    def not_like(self, pattern: str):
        return self._result('notlike', pattern)

    def in_(self, values: List):
        return self._result('in', list(values))

    def not_in(self, values: List):
        return self._result('notin', list(values))

    def between(self, start, end):
        return self._result('between', (start, end))


class FakeEntity:
    """虚拟实体 — 拦截属性访问，返回 ColumnProxy 而非实际值

    用于 Where Lambda 解析，让 e.status == 1 被转换为 ('status', ('eq', 1))
    """
    def __init__(self, entity_class: Type):
        self._entity_class = entity_class
        from ..core.base import get_entity_columns
        self._columns = get_entity_columns(entity_class)

    def __getattr__(self, name):
        if name in self._columns:
            return ColumnProxy(name)
        raise AttributeError(f"实体 {self._entity_class.__name__} 没有字段: {name}")


class WhereBuilder(BaseBuilder):
    def __init__(self, entity_class: Type = None, columns: Dict[str, dict] = None):
        """条件构建器

        Args:
            entity_class: 实体类（用于 Lambda 解析）
            columns: 字段元数据字典
        """
        super().__init__(entity_class)
        self._columns = columns or {}
        self._where_clauses = []
        self._where_values = []

    @property
    def where_clauses(self) -> List[str]:
        return self._where_clauses

    @property
    def where_values(self) -> List[Any]:
        return self._where_values

    def _parse_lambda_condition(self, condition: Callable) -> tuple:
        if not self._entity_class:
            return None, []

        fake_entity = FakeEntity(self._entity_class)
        try:
            result = condition(fake_entity)
        except Exception:
            return None, []

        # ColumnProxy 比较返回 (field_name, (op, value))
        if isinstance(result, tuple) and len(result) == 2:
            field_name, (op, value) = result
            if isinstance(field_name, str) and op in ('eq', 'ne', 'gt', 'ge', 'lt', 'le', 'like', 'notlike', 'in', 'notin', 'between'):
                col_name = self._get_column_name(field_name)
                return self._build_condition(col_name, op, value)

        return None, []

    def _build_condition(self, col_name: str, op: str, value: Any) -> tuple:
        if op == 'eq':
            if value is None:
                return f"{col_name} IS NULL", []
            return f"{col_name} = ?", [value]
        elif op == 'ne':
            if value is None:
                return f"{col_name} IS NOT NULL", []
            return f"{col_name} != ?", [value]
        elif op == 'gt':
            return f"{col_name} > ?", [value]
        elif op == 'ge':
            return f"{col_name} >= ?", [value]
        elif op == 'lt':
            return f"{col_name} < ?", [value]
        elif op == 'le':
            return f"{col_name} <= ?", [value]
        elif op == 'like':
            return f"{col_name} LIKE ?", [value]
        elif op == 'notlike':
            return f"{col_name} NOT LIKE ?", [value]
        elif op == 'in':
            if not value:
                return "1=0", []
            placeholders = ', '.join(['?'] * len(value))
            return f"{col_name} IN ({placeholders})", list(value)
        elif op == 'notin':
            if not value:
                return "1=1", []
            placeholders = ', '.join(['?'] * len(value))
            return f"{col_name} NOT IN ({placeholders})", list(value)
        elif op == 'between':
            if len(value) == 2:
                return f"{col_name} BETWEEN ? AND ?", list(value)
        return None, []

    def Where(self, condition: Union[Callable, dict]) -> 'WhereBuilder':
        if isinstance(condition, dict):
            for field_name, value in condition.items():
                if field_name in self._columns:
                    col_name = self._columns[field_name]['column_name']
                    if isinstance(value, tuple) and len(value) == 2:
                        op, val = value
                        clause, vals = self._build_condition(col_name, op, val)
                        if clause:
                            self._where_clauses.append(clause)
                            self._where_values.extend(vals)
                    elif value is None:
                        self._where_clauses.append(f"{col_name} IS NULL")
                    else:
                        self._where_clauses.append(f"{col_name} = ?")
                        self._where_values.append(value)
            return self

        if callable(condition):
            clause, values = self._parse_lambda_condition(condition)
            if clause:
                self._where_clauses.append(clause)
                self._where_values.extend(values)
            return self

        return self

    def WhereLike(self, field_expr: Callable, pattern: str) -> 'WhereBuilder':
        """模糊匹配 — LIKE"""
        field_name = self._resolve_field(field_expr)
        if field_name:
            col_name = self._get_column_name(field_name)
            self._where_clauses.append(f"{col_name} LIKE ?")
            self._where_values.append(pattern)
        return self

    def WhereNotLike(self, field_expr: Callable, pattern: str) -> 'WhereBuilder':
        """非模糊匹配 — NOT LIKE"""
        field_name = self._resolve_field(field_expr)
        if field_name:
            col_name = self._get_column_name(field_name)
            self._where_clauses.append(f"{col_name} NOT LIKE ?")
            self._where_values.append(pattern)
        return self

    def WhereIn(self, field_expr: Callable, values: List[Any]) -> 'WhereBuilder':
        field_name = self._resolve_field(field_expr)
        if field_name and values:
            col_name = self._get_column_name(field_name)
            placeholders = ', '.join(['?'] * len(values))
            self._where_clauses.append(f"{col_name} IN ({placeholders})")
            self._where_values.extend(values)
        return self

    def WhereNotIn(self, field_expr: Callable, values: List[Any]) -> 'WhereBuilder':
        field_name = self._resolve_field(field_expr)
        if field_name and values:
            col_name = self._get_column_name(field_name)
            placeholders = ', '.join(['?'] * len(values))
            self._where_clauses.append(f"{col_name} NOT IN ({placeholders})")
            self._where_values.extend(values)
        return self

    def WhereBetween(self, field_expr: Callable, start: Any, end: Any) -> 'WhereBuilder':
        field_name = self._resolve_field(field_expr)
        if field_name:
            col_name = self._get_column_name(field_name)
            self._where_clauses.append(f"{col_name} BETWEEN ? AND ?")
            self._where_values.extend([start, end])
        return self

    def WhereIsNull(self, field_expr: Callable) -> 'WhereBuilder':
        field_name = self._resolve_field(field_expr)
        if field_name:
            col_name = self._get_column_name(field_name)
            self._where_clauses.append(f"{col_name} IS NULL")
        return self

    def WhereIsNotNull(self, field_expr: Callable) -> 'WhereBuilder':
        field_name = self._resolve_field(field_expr)
        if field_name:
            col_name = self._get_column_name(field_name)
            self._where_clauses.append(f"{col_name} IS NOT NULL")
        return self

    def OrWhere(self, *conditions: Callable) -> 'WhereBuilder':
        """OR 条件 — 多个条件用 OR 连接

        用法:
            .OrWhere(
                lambda e: e.status == 1,
                lambda e: e.role > 2,
            )
        生成: WHERE (status = 1 OR role > 2)
        """
        clauses = []
        values = []
        for cond in conditions:
            clause, vals = self._parse_lambda_condition(cond)
            if clause:
                clauses.append(clause)
                values.extend(vals)

        if clauses:
            self._where_clauses.append('(' + ' OR '.join(clauses) + ')')
            self._where_values.extend(values)
        return self

    def reset(self):
        self._where_clauses = []
        self._where_values = []

    def has_conditions(self) -> bool:
        return len(self._where_clauses) > 0
