"""列描述符和表注解定义"""

from typing import Dict


def Table(table_name: str):
    """表注解 - 标记类的表名"""
    def decorator(cls):
        cls._table_name = table_name
        return cls
    return decorator


class ColumnDescriptor:
    """列描述符 - 用于存储字段的列信息"""
    def __init__(self, column_name: str, column_type: str = "TEXT", default=None, primary_key: bool = False, autoincrement: bool = False, index: bool = False):
        self.column_name = column_name
        self.column_type = column_type
        self.default = default
        self.primary_key = primary_key
        self.autoincrement = autoincrement
        self.index = index

    def __get__(self, obj, objtype=None):
        return getattr(obj, f'_col_{self.column_name}', self.default)

    def __set__(self, obj, value):
        setattr(obj, f'_col_{self.column_name}', value)


def Column(column_name: str, column_type: str = "TEXT", default=None, primary_key: bool = False, autoincrement: bool = False, index: bool = False):
    """字段注解 - 标记字段的列信息

    参数:
        column_name: 数据库列名
        column_type: 列类型 (TEXT, INTEGER, REAL, BIGINT, TIMESTAMP等)
        default: 默认值
        primary_key: 是否主键
        autoincrement: 是否自增
        index: 是否创建索引
    """
    return ColumnDescriptor(column_name, column_type, default, primary_key, autoincrement, index)


def get_entity_columns(entity_class) -> Dict[str, dict]:
    """获取实体类的字段信息（包含父类）"""
    columns = {}

    # 遍历类的继承链（包括所有父类）
    for cls in entity_class.__mro__:
        if cls is object:
            continue
        for attr_name in getattr(cls, '__dict__', {}):
            attr = cls.__dict__[attr_name]
            if isinstance(attr, ColumnDescriptor):
                if attr_name not in columns:  # 子类属性优先
                    columns[attr_name] = {
                        'column_name': attr.column_name,
                        'column_type': attr.column_type,
                        'default': attr.default,
                        'primary_key': attr.primary_key,
                        'autoincrement': attr.autoincrement,
                        'index': attr.index
                    }
    return columns