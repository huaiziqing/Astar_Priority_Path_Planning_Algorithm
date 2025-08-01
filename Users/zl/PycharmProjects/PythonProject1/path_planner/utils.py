"""
工具函数模块
"""

from typing import List, Optional
from .graph import Node


def print_path(path: Optional[List[Node]]) -> None:
    """
    打印路径
    
    Args:
        path: 路径节点列表
    """
    if path is None:
        print("未找到路径")
        return
    
    print("找到路径:")
    for i, node in enumerate(path):
        if i == len(path) - 1:
            print(f"{node.x},{node.y}")
        else:
            print(f"{node.x},{node.y} -> ", end='')


def print_paths(paths: List[Optional[List[Node]]]) -> None:
    """
    打印多个路径
    
    Args:
        paths: 路径列表
    """
    for i, path in enumerate(paths):
        print(f"路径 {i + 1}:")
        print_path(path)
        print()