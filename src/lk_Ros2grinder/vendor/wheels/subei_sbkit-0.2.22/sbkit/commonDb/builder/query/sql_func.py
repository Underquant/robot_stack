"""SqlFunc — 配合 Select 使用的 SQL 函数映射

与 SqlSugar 的 SqlFunc 风格一致，提供 SQL 映射函数。

用法:
    # 聚合查询
    db().Queryable(UserEntity).Select(lambda e: {
        'cnt': SqlFunc.AggregateCount(e.id),
        'name': e.name,
    }).ToList(dict_mode=True)

    # 字符串拼接
    db().Queryable(UserEntity).Select(lambda e: {
        'full_name': SqlFunc.MergeString(e.last_name, "'", e.first_name),
    }).ToList(dict_mode=True)

    # 简单字段别名
    db().Queryable(UserEntity).Select(lambda e: {
        'uid': e.id,
        'uname': e.username,
    }).ToList(dict_mode=True)
"""

from typing import Any, Optional, List


class SqlFuncResult:
    """SQL 函数结果 — 存储函数名、参数、别名等信息，供 SelectBuilder 渲染为 SQL"""
    def __init__(self, sql_fragment: str, alias: str = None):
        """
        Args:
            sql_fragment: 完整的 SQL 片段，如 "COUNT(id)"、"CONCAT(a, ' ', b)"
            alias: 别名，如 "cnt" → AS cnt
        """
        self.sql_fragment = sql_fragment
        self.alias = alias

    def render(self) -> str:
        """渲染为 SQL SELECT 子句中的片段"""
        if self.alias:
            return f"{self.sql_fragment} AS {self.alias}"
        return self.sql_fragment


class SqlFunc:
    """SQL 函数工具类 — 所有方法返回 SqlFuncResult"""

    @staticmethod
    def _resolve_column(col) -> str:
        """从 ColumnProxy 或字符串解析出数据库列名"""
        if hasattr(col, '_field_name'):
            return col._field_name
        return str(col)

    @staticmethod
    def _resolve_column_sql(col) -> str:
        """从任意值解析为 SQL 片段"""
        if isinstance(col, SqlFuncResult):
            return col.sql_fragment
        if hasattr(col, '_field_name'):
            return col._field_name
        return str(col)

    # ── 聚合函数 ──────────────────────────────────────────

    @classmethod
    def AggregateCount(cls, column, alias: str = None) -> SqlFuncResult:
        col = cls._resolve_column(column)
        return SqlFuncResult(f"COUNT({col})", alias)

    @classmethod
    def AggregateSum(cls, column, alias: str = None) -> SqlFuncResult:
        col = cls._resolve_column(column)
        return SqlFuncResult(f"SUM({col})", alias)

    @classmethod
    def AggregateAvg(cls, column, alias: str = None) -> SqlFuncResult:
        col = cls._resolve_column(column)
        return SqlFuncResult(f"AVG({col})", alias)

    @classmethod
    def AggregateMax(cls, column, alias: str = None) -> SqlFuncResult:
        col = cls._resolve_column(column)
        return SqlFuncResult(f"MAX({col})", alias)

    @classmethod
    def AggregateMin(cls, column, alias: str = None) -> SqlFuncResult:
        col = cls._resolve_column(column)
        return SqlFuncResult(f"MIN({col})", alias)

    # ── 字符串函数 ────────────────────────────────────────

    @classmethod
    def MergeString(cls, *parts) -> SqlFuncResult:
        """字符串拼接 — 对应 SQL 的 CONCAT

        SqlFunc.MergeString(e.last_name, ', ', e.first_name) → CONCAT(last_name, ', ', first_name)
        """
        resolved = [cls._resolve_column_sql(p) for p in parts]
        return SqlFuncResult(f"CONCAT({', '.join(resolved)})")

    @classmethod
    def Substring(cls, column, start: int, length: int = None,
                  alias: str = None) -> SqlFuncResult:
        """SUBSTR(column, start, length)"""
        col = cls._resolve_column(column)
        if length is not None:
            return SqlFuncResult(f"SUBSTR({col}, {start}, {length})", alias)
        return SqlFuncResult(f"SUBSTR({col}, {start})", alias)

    @classmethod
    def Length(cls, column, alias: str = None) -> SqlFuncResult:
        col = cls._resolve_column(column)
        return SqlFuncResult(f"LENGTH({col})", alias)

    @classmethod
    def Lower(cls, column, alias: str = None) -> SqlFuncResult:
        col = cls._resolve_column(column)
        return SqlFuncResult(f"LOWER({col})", alias)

    @classmethod
    def Upper(cls, column, alias: str = None) -> SqlFuncResult:
        col = cls._resolve_column(column)
        return SqlFuncResult(f"UPPER({col})", alias)

    @classmethod
    def Trim(cls, column, alias: str = None) -> SqlFuncResult:
        col = cls._resolve_column(column)
        return SqlFuncResult(f"TRIM({col})", alias)

    # ── 日期函数 ──────────────────────────────────────────

    @classmethod
    def DateFormat(cls, column, fmt: str, alias: str = None) -> SqlFuncResult:
        """日期格式化 — 跨数据库兼容

        默认用 strftime('%Y-%m-%d', column) 风格（SQLite），
        可在数据库迁移时替换为 DATE_FORMAT(column, '%Y-%m-%d')（MySQL）
        """
        col = cls._resolve_column(column)
        return SqlFuncResult(f"strftime('{fmt}', {col})", alias)

    @classmethod
    def Year(cls, column, alias: str = None) -> SqlFuncResult:
        col = cls._resolve_column(column)
        return SqlFuncResult(f"strftime('%Y', {col})", alias)

    @classmethod
    def Month(cls, column, alias: str = None) -> SqlFuncResult:
        col = cls._resolve_column(column)
        return SqlFuncResult(f"strftime('%m', {col})", alias)

    @classmethod
    def Day(cls, column, alias: str = None) -> SqlFuncResult:
        col = cls._resolve_column(column)
        return SqlFuncResult(f"strftime('%d', {col})", alias)

    # ── 条件函数 ──────────────────────────────────────────

    @classmethod
    def HasValue(cls, column, alias: str = None) -> SqlFuncResult:
        """IS NOT NULL AND != '' """
        col = cls._resolve_column(column)
        return SqlFuncResult(f"({col} IS NOT NULL AND {col} != '')", alias)

    @classmethod
    def IsNull(cls, column, default_value, alias: str = None) -> SqlFuncResult:
        """IFNULL(column, default_value)"""
        col = cls._resolve_column(column)
        # 如果默认值是数字或 None
        if default_value is None:
            return SqlFuncResult(f"IFNULL({col}, NULL)", alias)
        if isinstance(default_value, (int, float)):
            return SqlFuncResult(f"IFNULL({col}, {default_value})", alias)
        return SqlFuncResult(f"IFNULL({col}, '{default_value}')", alias)
