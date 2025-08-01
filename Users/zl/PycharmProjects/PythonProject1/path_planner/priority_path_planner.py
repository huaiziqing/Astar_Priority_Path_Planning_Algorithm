"""
优先级路径规划器模块
根据x坐标值设定优先级，然后按优先级顺序规划路径
"""

from typing import List, Tuple, Set, Optional, Dict
from collections import defaultdict
import math
from .graph import Graph, Node
from .a_star import AStarPathfinder
from .waypoint_planner import PathfinderWithConstraints


class PriorityPathPlanner:
    """优先级路径规划器"""
    
    def __init__(self, graph: Graph):
        self.graph = graph
        self.pathfinder = AStarPathfinder(graph)
        self.constraint_pathfinder = PathfinderWithConstraints(graph)
    
    def calculate_priority(self, node: Node) -> int:
        """
        根据x坐标计算节点优先级
        x=10 -> 优先级1
        x=15 -> 优先级2
        x=20 -> 优先级3
        其他x值根据距离这三个值的远近确定优先级
        
        Args:
            node: 节点
            
        Returns:
            优先级（数字越小优先级越高）
        """
        # 定义优先级参考点
        priority_points = [10, 15, 20]
        priorities = [1, 2, 3]
        
        # 计算到各参考点的距离
        distances = [abs(node.x - point) for point in priority_points]
        
        # 找到最近的参考点
        min_distance_idx = distances.index(min(distances))
        
        return priorities[min_distance_idx]
    
    def group_nodes_by_priority(self, nodes: List[Node]) -> Dict[int, List[Node]]:
        """
        根据优先级对节点进行分组
        
        Args:
            nodes: 节点列表
            
        Returns:
            按优先级分组的节点字典
        """
        priority_groups = defaultdict(list)
        
        for node in nodes:
            priority = self.calculate_priority(node)
            priority_groups[priority].append(node)
        
        return priority_groups
    
    def find_nearest_node(self, source: Node, candidates: List[Node]) -> Optional[Node]:
        """
        在候选节点中找到距离源节点最近的节点
        
        Args:
            source: 源节点
            candidates: 候选节点列表
            
        Returns:
            最近的节点，如果候选列表为空则返回None
        """
        if not candidates:
            return None
            
        min_distance = float('inf')
        nearest_node = None
        
        for node in candidates:
            distance = math.sqrt((source.get_x() - node.get_x())**2 + (source.get_y() - node.get_y())**2)
            if distance < min_distance:
                min_distance = distance
                nearest_node = node
                
        return nearest_node
    
    def plan_priority_paths(self, 
                           start_points: List[Node], 
                           target_points: List[Node]) -> List[Optional[List[Node]]]:
        """
        按优先级规划路径
        先让起始点单独运行到终点，然后向后扫描优先级区域，
        如果区域内有需要到达的点，就根据第一次规划路线重新进行计算
        
        Args:
            start_points: 起始点列表
            target_points: 目标点列表
            
        Returns:
            路径列表
        """
        if len(start_points) != len(target_points):
            raise ValueError("起始点和目标点数量必须相同")
        
        # 按优先级对目标点进行分组
        priority_groups = self.group_nodes_by_priority(target_points)
        
        # 初始化结果
        paths: List[Optional[List[Node]]] = [None] * len(start_points)
        occupied_edges: Set[Tuple[str, str]] = set()
        occupied_nodes: Set[str] = set()
        
        # 首先为每个起始点规划到其目标点的初始路径
        initial_paths = []
        for i, (start, goal) in enumerate(zip(start_points, target_points)):
            path = self.constraint_pathfinder.find_path_with_constraints(
                start, goal, occupied_edges, occupied_nodes)
            
            if path is not None:
                initial_paths.append((i, path))
                # 标记路径上的边和节点为已占用
                self._occupy_path_edges(path, occupied_edges)
                self._occupy_path_nodes(path, occupied_nodes)
            else:
                initial_paths.append((i, None))
        
        # 按优先级顺序处理各组
        sorted_priorities = sorted(priority_groups.keys())
        
        # 为每个优先级组规划路径
        for priority in sorted_priorities:
            nodes_in_priority = priority_groups[priority]
            if not nodes_in_priority:
                continue
                
            # 对于每个起始点，检查是否需要访问此优先级组中的节点
            for i, (start, goal) in enumerate(zip(start_points, target_points)):
                # 如果初始路径规划失败，跳过
                if initial_paths[i][1] is None:
                    continue
                    
                # 找到此优先级组中距离起始点最近的节点
                nearest_in_priority = self.find_nearest_node(start, nodes_in_priority)
                if nearest_in_priority is None:
                    continue
                    
                # 规划从起始点到优先级组中最近节点的路径
                path_to_priority = self.constraint_pathfinder.find_path_with_constraints(
                    start, nearest_in_priority, occupied_edges, occupied_nodes)
                
                if path_to_priority is not None:
                    # 成功规划到优先级节点的路径
                    # 然后从该节点规划到原始目标点
                    path_from_priority = self.constraint_pathfinder.find_path_with_constraints(
                        nearest_in_priority, goal, occupied_edges, occupied_nodes)
                    
                    if path_from_priority is not None:
                        # 合并路径
                        # 去掉重复节点
                        full_path = path_to_priority[:-1] + path_from_priority
                        paths[i] = full_path
                        
                        # 更新占用信息
                        self._occupy_path_edges(full_path, occupied_edges)
                        self._occupy_path_nodes(full_path, occupied_nodes)
                    else:
                        # 无法从优先级节点到目标点，回退使用初始路径
                        paths[i] = initial_paths[i][1]
                else:
                    # 无法到达优先级节点，使用初始路径
                    paths[i] = initial_paths[i][1]
        
        # 对于未处理的路径，使用初始路径
        for i in range(len(paths)):
            if paths[i] is None:
                paths[i] = initial_paths[i][1]
                
        return paths
    
    def _occupy_path_edges(self, path: List[Node], occupied_edges: Set[Tuple[str, str]]):
        """
        将路径上的边标记为已占用
        
        Args:
            path: 路径节点列表
            occupied_edges: 已占用边集合
        """
        for i in range(len(path) - 1):
            edge_start = path[i]
            edge_end = path[i + 1]
            occupied_edges.add((edge_start.get_id(), edge_end.get_id()))
            # 如果是无向图，也添加反向边
            occupied_edges.add((edge_end.get_id(), edge_start.get_id()))
    
    def _occupy_path_nodes(self, path: List[Node], occupied_nodes: Set[str]):
        """
        将路径上的节点标记为已占用
        
        Args:
            path: 路径节点列表
            occupied_nodes: 已占用节点集合
        """
        for node in path:
            occupied_nodes.add(node.id)