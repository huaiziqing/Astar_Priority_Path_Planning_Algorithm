"""
图结构定义模块
"""

import heapq
from typing import List, Tuple, Dict, Set, Union
from dataclasses import dataclass


@dataclass
class Node:
    """图节点"""
    x: Union[int, float]
    y: Union[int, float]
    id: str = None
    
    def __post_init__(self):
        if self.id is None:
            # 保留一位小数的精度，避免浮点数精度问题
            self.id = f"{round(self.x, 1)},{round(self.y, 1)}"
    
    def __hash__(self):
        return hash(self.id)
    
    def __eq__(self, other):
        if isinstance(other, Node):
            return self.id == other.id
        return False
    
    def __lt__(self, other):
        """添加比较方法以支持优先队列"""
        if isinstance(other, Node):
            return self.id < other.id
        return NotImplemented


@dataclass
class Edge:
    """图边"""
    start: Node
    end: Node
    weight: float = 1.0


class Graph:
    """图结构"""
    
    def __init__(self):
        self.nodes: Dict[str, Node] = {}
        self.edges: Dict[str, List[Edge]] = {}
        self.edge_set: Set[Tuple[str, str]] = set()  # 用于快速检查边是否存在
        self.min_x = float('inf')
        self.max_x = float('-inf')
        self.min_y = float('inf')
        self.max_y = float('-inf')
    
    def add_node(self, node: Node):
        """添加节点"""
        self.nodes[node.id] = node
        if node.id not in self.edges:
            self.edges[node.id] = []
        
        # 更新坐标范围
        self.min_x = min(self.min_x, node.x)
        self.max_x = max(self.max_x, node.x)
        self.min_y = min(self.min_y, node.y)
        self.max_y = max(self.max_y, node.y)
    
    def add_edge(self, start: Node, end: Node, weight: float = 1.0, bidirectional: bool = True):
        """添加边"""
        # 确保节点存在
        if start.id not in self.nodes:
            self.add_node(start)
        if end.id not in self.nodes:
            self.add_node(end)
        
        # 添加边
        edge = Edge(start, end, weight)
        self.edges[start.id].append(edge)
        self.edge_set.add((start.id, end.id))
        
        # 如果是双向边，添加反向边
        if bidirectional:
            reverse_edge = Edge(end, start, weight)
            self.edges[end.id].append(reverse_edge)
            self.edge_set.add((end.id, start.id))
    
    def get_neighbors(self, node: Node) -> List[Node]:
        """获取节点的邻居"""
        if node.id not in self.edges:
            return []
        return [edge.end for edge in self.edges[node.id]]
    
    def get_edge_weight(self, start: Node, end: Node) -> float:
        """获取边的权重"""
        if (start.id, end.id) in self.edge_set:
            for edge in self.edges[start.id]:
                if edge.end == end:
                    return edge.weight
        return float('inf')  # 无边则返回无穷大
    
    def get_bounds(self):
        """获取图的边界坐标"""
        return self.min_x, self.max_x, self.min_y, self.max_y