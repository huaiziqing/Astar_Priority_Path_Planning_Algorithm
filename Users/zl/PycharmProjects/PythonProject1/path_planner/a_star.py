"""
A*算法实现模块
"""
import heapq
import math
from typing import List, Dict, Set, Optional, Tuple
from .graph import Graph, Node


class AStarPathfinder:
    """A*路径查找器"""
    
    def __init__(self, graph: Graph):
        self.graph = graph
    
    def heuristic(self, node1: Node, node2: Node) -> float:
        """启发式函数（欧几里得距离）"""
        return math.sqrt((node1.x - node2.x) ** 2 + (node1.y - node2.y) ** 2)
    
    def find_path(self, start: Node, goal: Node, occupied_edges: Set[Tuple[str, str]] = None) -> Optional[List[Node]]:
        """
        使用A*算法查找从起点到终点的最短路径
        
        Args:
            start: 起点
            goal: 终点
            occupied_edges: 已被占用的边集合
            
        Returns:
            找到的路径，如果找不到则返回None
        """
        if occupied_edges is None:
            occupied_edges = set()
        
        # 使用A*算法查找路径，不考虑节点占用
        return self._find_path_a_star(start, goal, occupied_edges, set())
    
    def find_path_with_constraints(self, start: Node, goal: Node, 
                                   occupied_edges: Set[Tuple[str, str]], 
                                   occupied_nodes: Set[str]) -> Optional[List[Node]]:
        """
        使用A*算法查找从起点到终点的最短路径，并避开已占用的边和节点
        
        Args:
            start: 起点
            goal: 终点
            occupied_edges: 已被占用的边集合
            occupied_nodes: 已被占用的节点集合
            
        Returns:
            找到的路径，如果找不到则返回None
        """
        # 首先尝试在现有约束下查找路径
        path = self._find_path_a_star(start, goal, occupied_edges, occupied_nodes)
        
        # 如果找不到路径，尝试放松节点约束（但保持边约束）
        if path is None:
            path = self.find_path(start, goal, occupied_edges)
        
        return path
    
    def _find_path_a_star(self, start: Node, goal: Node,
                          occupied_edges: Set[Tuple[str, str]], 
                          occupied_nodes: Set[str]) -> Optional[List[Node]]:
        """
        A*算法核心实现
        
        Args:
            start: 起点
            goal: 终点
            occupied_edges: 已被占用的边集合
            occupied_nodes: 已被占用的节点集合
            
        Returns:
            找到的路径，如果找不到则返回None
        """
        # 初始化
        open_set = [(0, start)]  # 优先队列，存储(f_score, node)
        came_from: Dict[str, Node] = {}  # 记录路径
        
        # g_score: 从起点到当前节点的实际代价
        g_score: Dict[str, float] = {node_id: float('inf') for node_id in self.graph.nodes}
        g_score[start.id] = 0
        
        # f_score: g_score + 启发式函数估算的到终点的代价
        f_score: Dict[str, float] = {node_id: float('inf') for node_id in self.graph.nodes}
        f_score[start.id] = self.heuristic(start, goal)
        
        open_set_hash: Set[str] = {start.id}  # 用于快速检查节点是否在open_set中
        
        while open_set:
            # 获取f_score最小的节点
            current = heapq.heappop(open_set)[1]
            open_set_hash.remove(current.id)
            
            # 到达目标节点
            if current == goal:
                # 重构路径
                path = []
                current_node = current
                while current_node.id in came_from:
                    path.append(current_node)
                    current_node = came_from[current_node.id]
                path.append(start)
                path.reverse()
                return path
            
            # 遍历邻居节点
            for neighbor in self.graph.get_neighbors(current):
                # 检查节点是否被占用（除了目标节点）
                if neighbor.id in occupied_nodes and neighbor != goal:
                    continue
                
                # 检查边是否被占用
                if (current.id, neighbor.id) in occupied_edges:
                    continue
                
                # 计算从起点经过当前节点到邻居节点的代价
                tentative_g_score = g_score[current.id] + self.graph.get_edge_weight(current, neighbor)
                
                # 如果找到更优路径
                if tentative_g_score < g_score[neighbor.id]:
                    came_from[neighbor.id] = current
                    g_score[neighbor.id] = tentative_g_score
                    f_score[neighbor.id] = tentative_g_score + self.heuristic(neighbor, goal)
                    
                    if neighbor.id not in open_set_hash:
                        heapq.heappush(open_set, (f_score[neighbor.id], neighbor))
                        open_set_hash.add(neighbor.id)
        
        # 没有找到路径
        return None
