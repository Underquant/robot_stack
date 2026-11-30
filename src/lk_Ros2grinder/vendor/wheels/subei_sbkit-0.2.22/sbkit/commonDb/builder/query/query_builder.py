"""SQL 查询构建器 — 参考 SqlSugar 风格，支持 Lambda 表达式链式调用"""

from typing import Type, Dict, Any, Optional, List, Callable, Union

from .._base import BaseBuilder
from ..where_builder import WhereBuilder, FakeEntity, ColumnProxy
from .select_builder import SelectBuilder
from .page_builder import PageBuilder
from .sql_func import SqlFuncResult


class QueryBuilder(BaseBuilder):
    def __init__(self, entity_class: Type, db_instance=None):
        super().__init__(entity_class, db_instance)
        self._table_name = getattr(entity_class, '_table_name', entity_class.__name__)
        self._alias_table_name = None
        from ...core.base import get_entity_columns
        self._columns = get_entity_columns(entity_class)
        self._select_builder = SelectBuilder(entity_class, self._columns)
        self._where_builder = WhereBuilder(entity_class, self._columns)
        self._order_by_clauses = []
        self._group_by_fields = []
        self._having_clauses = []
        self._having_values = []
        self._page_builder = PageBuilder()

    @property
    def _where_clauses(self):
        return self._where_builder.where_clauses

    @property
    def _where_values(self):
        return self._where_builder.where_values

    @property
    def _select_fields(self):
        return self._select_builder.select_fields

    @property
    def _limit(self):
        return self._page_builder.limit

    @property
    def _offset(self):
        return self._page_builder.offset

    def _resolve_group_item(self, expr) -> Optional[str]:
        """解析 GroupBy 项 → SQL 片段（字段或函数）"""
        if not callable(expr):
            return str(expr)
        fake = FakeEntity(self._entity_class)
        try:
            result = expr(fake)
        except Exception:
            return None
        if isinstance(result, SqlFuncResult):
            return result.sql_fragment
        if isinstance(result, ColumnProxy):
            col_name = self._get_column_name(result._field_name)
            return col_name
        if isinstance(result, str):
            return self._get_column_name(result)
        return None

    def AS(self, table_name: str) -> 'QueryBuilder':
        """设置表别名 — FROM table_name AS alias"""
        self._alias_table_name = table_name
        return self

    def Where(self, condition: Union[Callable, dict]) -> 'QueryBuilder':
        """设置查询条件 — 支持 Lambda 和字典两种方式"""
        self._where_builder.Where(condition)
        return self

    def WhereLike(self, field_expr: Callable, pattern: str) -> 'QueryBuilder':
        self._where_builder.WhereLike(field_expr, pattern)
        return self

    def WhereNotLike(self, field_expr: Callable, pattern: str) -> 'QueryBuilder':
        self._where_builder.WhereNotLike(field_expr, pattern)
        return self

    def WhereIn(self, field_expr: Callable, values: List[Any]) -> 'QueryBuilder':
        self._where_builder.WhereIn(field_expr, values)
        return self

    def WhereNotIn(self, field_expr: Callable, values: List[Any]) -> 'QueryBuilder':
        self._where_builder.WhereNotIn(field_expr, values)
        return self

    def WhereBetween(self, field_expr: Callable, start: Any, end: Any) -> 'QueryBuilder':
        self._where_builder.WhereBetween(field_expr, start, end)
        return self

    def WhereIsNull(self, field_expr: Callable) -> 'QueryBuilder':
        self._where_builder.WhereIsNull(field_expr)
        return self

    def WhereIsNotNull(self, field_expr: Callable) -> 'QueryBuilder':
        self._where_builder.WhereIsNotNull(field_expr)
        return self

    def OrWhere(self, *conditions: Callable) -> 'QueryBuilder':
        self._where_builder.OrWhere(*conditions)
        return self

    def OrderBy(self, field_expr: Callable, desc: bool = False) -> 'QueryBuilder':
        """排序 — 默认 ASC，desc=True 时 DESC"""
        field_name = self._resolve_field(field_expr)
        if field_name:
            col_name = self._get_column_name(field_name)
            direction = "DESC" if desc else "ASC"
            self._order_by_clauses.append(f"{col_name} {direction}")
        return self

    def OrderByDesc(self, field_expr: Callable) -> 'QueryBuilder':
        return self.OrderBy(field_expr, desc=True)

    def GroupBy(self, *field_exprs: Callable) -> 'QueryBuilder':
        """分组 — 支持多种模式

        1. 单字段: .GroupBy(lambda e: e.role)
        2. 多字段: .GroupBy(lambda e: e.role, lambda e: e.status)
        3. 含函数: .GroupBy(lambda e: SqlFunc.Year(e.created_at))
        4. 字典模式: .GroupBy(lambda e: {'r': e.role, 'y': SqlFunc.Year(e.created_at)})
        """
        for expr in field_exprs:
            if callable(expr):
                fake = FakeEntity(self._entity_class)
                try:
                    result = expr(fake)
                except Exception:
                    continue

                # 字典模式: 取 values 作为分组项
                if isinstance(result, dict):
                    for value in result.values():
                        item = self._resolve_group_item(lambda _: value if callable(value) else value)
                        if item and item not in self._group_by_fields:
                            self._group_by_fields.append(item)
                    continue

                # 单表达式: ColumnProxy / SqlFuncResult / str
                item = self._resolve_group_item(expr)
                if item and item not in self._group_by_fields:
                    self._group_by_fields.append(item)
            else:
                item = str(expr)
                if item not in self._group_by_fields:
                    self._group_by_fields.append(item)
        return self

    def Having(self, expression: str, *values) -> 'QueryBuilder':
        """HAVING — 支持 SQL 字符串方式

        用法: .Having("COUNT(id) > ?", 5)
        """
        self._having_clauses.append(expression)
        self._having_values.extend(values)
        return self

    def Select(self, *field_exprs: Callable) -> 'QueryBuilder':
        self._select_builder.Select(*field_exprs)
        return self

    def SelectAll(self) -> 'QueryBuilder':
        self._select_builder.SelectAll()
        return self

    def SelectDistinct(self) -> 'QueryBuilder':
        self._select_builder.SelectDistinct()
        return self

    def SelectColumns(self, *columns) -> 'QueryBuilder':
        self._select_builder.SelectColumns(*columns)
        return self

    def SelectCount(self, field_expr: Callable = None, alias: str = None) -> 'QueryBuilder':
        self._select_builder.SelectCount(field_expr, alias)
        return self

    def SelectSum(self, field_expr: Callable, alias: str = None) -> 'QueryBuilder':
        self._select_builder.SelectSum(field_expr, alias)
        return self

    def SelectMax(self, field_expr: Callable, alias: str = None) -> 'QueryBuilder':
        self._select_builder.SelectMax(field_expr, alias)
        return self

    def SelectMin(self, field_expr: Callable, alias: str = None) -> 'QueryBuilder':
        self._select_builder.SelectMin(field_expr, alias)
        return self

    def SelectAvg(self, field_expr: Callable, alias: str = None) -> 'QueryBuilder':
        self._select_builder.SelectAvg(field_expr, alias)
        return self

    def Take(self, limit: int) -> 'QueryBuilder':
        self._page_builder.Take(limit)
        return self

    def Skip(self, offset: int) -> 'QueryBuilder':
        self._page_builder.Skip(offset)
        return self

    def Page(self, page: int, page_size: int) -> 'QueryBuilder':
        self._page_builder.Page(page, page_size)
        return self

    def build_sql(self, count: bool = False) -> tuple:
        table = self._alias_table_name or self._table_name

        if count:
            sql = "SELECT COUNT(*) FROM " + table
        else:
            sql = self._select_builder.build_select_sql(table)

        if self._where_clauses:
            sql += " WHERE " + " AND ".join(self._where_clauses)

        if self._group_by_fields:
            sql += " GROUP BY " + ", ".join(self._group_by_fields)

        if self._having_clauses:
            sql += " HAVING " + " AND ".join(self._having_clauses)

        if self._order_by_clauses and not count:
            sql += " ORDER BY " + ", ".join(self._order_by_clauses)

        if not count:
            values = list(self._where_values)
            sql, values = self._page_builder.build_pagination_sql(sql, values)
        else:
            values = list(self._where_values)

        all_values = values + self._having_values
        return sql, tuple(all_values)

    def ToList(self, db_instance=None, dict_mode=False) -> Union[List[Any], List[Dict]]:
        """查询列表 — 不分页，直接返回数据列表

        实体模式: db().Queryable(UserEntity).Where(...).ToList()
        字典模式: db().Queryable(UserEntity).Where(...).ToList(dict_mode=True)
        """
        _db = self._resolve_db(db_instance)
        from ...utils.serializer import row_to_entity
        sql, params = self.build_sql()
        rows = _db.execute_sql(sql, params)
        if dict_mode:
            return rows
        return [row_to_entity(row, self._entity_class, self._columns) for row in rows]

    def ToPageList(self, page: int, page_size: int, db_instance=None,
                   dict_mode=False) -> Dict[str, Any]:
        """分页查询 — SqlSugar 风格终端方法

        用法:
            result = db().Queryable(UserEntity).Where(...).ToPageList(1, 10)

            # 返回: {items: [...], total: N, page: N, page_size: N, total_pages: N}
            # 字典模式: .ToPageList(1, 10, dict_mode=True)
        """
        _db = self._resolve_db(db_instance)
        from ...utils.serializer import row_to_entity

        # 设置分页并查总数
        self._page_builder.Page(page, page_size)
        total = self.Count(db_instance)
        self._page_builder.set_total(total)

        # 查数据
        sql, params = self.build_sql()
        rows = _db.execute_sql(sql, params)

        if dict_mode:
            items = rows
        else:
            items = [row_to_entity(row, self._entity_class, self._columns) for row in rows]

        return {
            'items': items,
            'total': total,
            'page': self._page_builder.page,
            'page_size': self._page_builder.page_size,
            'total_pages': self._page_builder.total_pages,
        }

    def First(self, db_instance=None) -> Optional[Any]:
        """第一条（实体模式）— LIMIT 1"""
        self._page_builder.Take(1)
        result = self.ToList(db_instance)
        return result[0] if result else None

    def FirstDict(self, db_instance=None) -> Optional[Dict[str, Any]]:
        """第一条（字典模式）— LIMIT 1"""
        self._page_builder.Take(1)
        result = self.ToList(db_instance, dict_mode=True)
        return result[0] if result else None

    def Single(self, db_instance=None) -> Optional[Any]:
        """第一条（同 First）"""
        return self.First(db_instance)

    def InSingle(self, pk_value: Any, db_instance=None) -> Optional[Any]:
        _db = self._resolve_db(db_instance)
        pk_col = None
        for field_name, col_info in self._columns.items():
            if col_info['primary_key']:
                pk_col = col_info['column_name']
                break
        if pk_col:
            self._where_builder.where_clauses.append(f"{pk_col} = ?")
            self._where_builder.where_values.append(pk_value)
            self._page_builder.Take(1)
        return self.First(_db)

    def Count(self, db_instance=None) -> int:
        """返回符合条件的总数 — SELECT COUNT(*)"""
        _db = self._resolve_db(db_instance)
        sql, params = self.build_sql(count=True)
        rows = _db.execute_sql(sql, params)
        return rows[0][next(iter(rows[0]))] if rows else 0

    def Any(self, db_instance=None) -> bool:
        """判断是否存在符合条件的记录"""
        return self.Count(db_instance) > 0

    def Sum(self, field_expr: Callable, db_instance=None) -> Optional[Any]:
        _db = self._resolve_db(db_instance)
        field_name = self._resolve_field(field_expr)
        if field_name:
            col_name = self._get_column_name(field_name)
            table = self._alias_table_name or self._table_name
            sql = f"SELECT SUM({col_name}) FROM {table}"
            if self._where_clauses:
                sql += " WHERE " + " AND ".join(self._where_clauses)
            rows = _db.execute_sql(sql, tuple(self._where_values))
            return rows[0][next(iter(rows[0]))] if rows else None
        return None

    def Max(self, field_expr: Callable, db_instance=None) -> Optional[Any]:
        _db = self._resolve_db(db_instance)
        field_name = self._resolve_field(field_expr)
        if field_name:
            col_name = self._get_column_name(field_name)
            table = self._alias_table_name or self._table_name
            sql = f"SELECT MAX({col_name}) FROM {table}"
            if self._where_clauses:
                sql += " WHERE " + " AND ".join(self._where_clauses)
            rows = _db.execute_sql(sql, tuple(self._where_values))
            return rows[0][next(iter(rows[0]))] if rows else None
        return None

    def Min(self, field_expr: Callable, db_instance=None) -> Optional[Any]:
        _db = self._resolve_db(db_instance)
        field_name = self._resolve_field(field_expr)
        if field_name:
            col_name = self._get_column_name(field_name)
            table = self._alias_table_name or self._table_name
            sql = f"SELECT MIN({col_name}) FROM {table}"
            if self._where_clauses:
                sql += " WHERE " + " AND ".join(self._where_clauses)
            rows = _db.execute_sql(sql, tuple(self._where_values))
            return rows[0][next(iter(rows[0]))] if rows else None
        return None

    def Avg(self, field_expr: Callable, db_instance=None) -> Optional[Any]:
        _db = self._resolve_db(db_instance)
        field_name = self._resolve_field(field_expr)
        if field_name:
            col_name = self._get_column_name(field_name)
            table = self._alias_table_name or self._table_name
            sql = f"SELECT AVG({col_name}) FROM {table}"
            if self._where_clauses:
                sql += " WHERE " + " AND ".join(self._where_clauses)
            rows = _db.execute_sql(sql, tuple(self._where_values))
            return rows[0][next(iter(rows[0]))] if rows else None
        return None


def Queryable(entity_class: Type, db_instance=None) -> QueryBuilder:
    """创建查询构建器（独立函数，兼容 db().Queryable 风格）"""
    return QueryBuilder(entity_class, db_instance)


def query(entity_class: Type) -> QueryBuilder:
    """创建查询构建器（简写）"""
    return QueryBuilder(entity_class)
