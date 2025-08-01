"""
带约束条件的路径查找器模块
支持在规划路径时同时考虑边和节点的约束条件
"""

from typing import List, Tuple, Set, Optional
from .graph import Graph, Node
from .a_star import AStarPathfinder


class PathfinderWithConstraints(AStarPathfinder):
    """带约束条件的路径查找器"""
    
    def find_path_with_constraints(self, 
                                   start: Node, 
                                   goal: Node,
                                   forbidden_edges: Set[Tuple[str, str]] = None,
                                   forbidden_nodes: Set[str] = None) -> Optional[List[Node]]:
        """
        查找从起始点到目标点的路径，避开指定的边和节点
        
        Args:
            start: 起始节点
            goal: 目标节点
            forbidden_edges: 禁止使用的边集合
            forbidden_nodes: 禁止经过的节点集合
            
        Returns:
            路径节点列表，如果无法规划则返回None
        """
        # 如果没有提供约束条件，初始化为空集合
        if forbidden_edges is None:
            forbidden_edges = set()
        if forbidden_nodes is None:
            forbidden_nodes = set()
        
        # 检查起点或终点是否被禁止
        if start.id in forbidden_nodes or goal.id in forbidden_nodes:
            return None
        
        # 临时移除被禁止的节点和边
        removed_nodes = {}
        removed_edges = {}
        
        # 移除被禁止的节点
        for node_id in forbidden_nodes:
            if node_id in self.graph.nodes:
                removed_nodes[node_id] = self.graph.nodes.pop(node_id)
        
        # 移除被禁止的边
        for edge in forbidden_edges:
            start_id, end_id = edge
            if start_id in self.graph.edges and end_id in self.graph.edges[start_id]:
                removed_edges.setdefault(start_id, {})[end_id] = self.graph.edges[start_id][end_id]
                del self.graph.edges[start_id][end_id]
        
        # 使用A*算法查找路径
        path = self.find_path(start, goal)
        
        # 恢复被移除的节点和边
        for node_id, node in removed_nodes.items():
            self.graph.nodes[node_id] = node
            
        for start_id, edges in removed_edges.items():
            for end_id, weight in edges.items():
                self.graph.edges[start_id][end_id] = weight
        
        return path
"""
路标点路径规划器模块
支持每个起始点经过多个中间点再到达目标点的路径规划
"""

from typing import List, Tuple, Set, Optional, Dict
from .graph import Graph, Node
from .a_star import AStarPathfinder


class WaypointPathPlanner:
    """路标点路径规划器"""
    
    def __init__(self, graph: Graph):
        self.graph = graph
        self.pathfinder = AStarPathfinder(graph)
    
    def plan_paths_with_waypoints(self, 
                                  starts: List[Node], 
                                  waypoints: List[List[Node]], 
                                  goals: List[Node]) -> List[Optional[List[Node]]]:
        """
        为多个起始点规划经过指定中间点到达目标点的路径，并确保路径不交叉
        
        Args:
            starts: 起始点列表
            waypoints: 每个起始点对应的中间点列表
            goals: 目标点列表
            
        Returns:
            路径列表，每个元素对应一个完整路径（包含起始点、中间点和目标点），如果无法规划则为None
        """
        if not (len(starts) == len(waypoints) == len(goals)):
            raise ValueError("起始点、中间点列表和目标点数量必须相同")
        
        paths: List[Optional[List[Node]]] = [None] * len(starts)
        occupied_edges: Set[Tuple[str, str]] = set()
        occupied_nodes: Set[str] = set()
        
        # 为每个起始点规划路径，按顺序处理以实现智能避让
        for i, (start, waypoint_list, goal) in enumerate(zip(starts, waypoints, goals)):
            # 构建完整路径：起始点 -> 中间点1 -> 中间点2 -> ... -> 目标点
            path_sequence = [start] + waypoint_list + [goal]
            
            # 逐段规划路径
            segment_paths = []
            current_start = start
            
            success = True
            for j in range(1, len(path_sequence)):
                next_point = path_sequence[j]
                
                # 尝试规划从当前点到下一个点的路径，避开已占用的边和节点
                segment_path = self.pathfinder.find_path_with_constraints(
                    current_start, next_point, occupied_edges, occupied_nodes)
                
                if segment_path is None:
                    success = False
                    break
                
                # 添加路径段（去除重复点）
                segment_paths.append(segment_path)
                
                # 下一段的起始点是当前段的终点
                current_start = next_point
            
            # 如果所有段都规划成功，则合并路径并更新全局占用信息
            if success:
                # 合并所有段的路径
                if len(segment_paths) == 1:
                    full_path = segment_paths[0]
                else:
                    full_path = segment_paths[0][:-1]  # 添加第一段，但去掉最后一个点（避免重复）
                    for segment in segment_paths[1:-1]:
                        full_path.extend(segment[:-1])  # 添加中间段，但去掉最后一个点
                    full_path.extend(segment_paths[-1])  # 添加最后一段所有点
                
                paths[i] = full_path
                
                # 将路径上的边和节点标记为已占用
                self._occupy_path_edges(full_path, occupied_edges)
                self._occupy_path_nodes(full_path, occupied_nodes)
        
        return paths
    
    def plan_paths_flexible(self, 
                            starts: List[Node], 
                            goals: List[Node]) -> List[Optional[List[Node]]]:
        """
        为多个起始点规划到达目标点的路径，允许绕道其他象限，并确保路径节点和边都不交叉
        
        Args:
            starts: 起始点列表
            goals: 目标点列表
            
        Returns:
            路径列表，每个元素对应一个完整路径，如果无法规划则为None
        """
        if len(starts) != len(goals):
            raise ValueError("起始点和目标点数量必须相同")
        
        paths: List[Optional[List[Node]]] = [None] * len(starts)
        occupied_edges: Set[Tuple[str, str]] = set()
        occupied_nodes: Set[str] = set()
        
        # 为每个起始点规划路径，按顺序处理以实现智能避让
        for i, (start, goal) in enumerate(zip(starts, goals)):
            # 尝试规划从起始点到目标点的路径，避开已占用的边和节点
            path = self.pathfinder.find_path_with_constraints(start, goal, occupied_edges, occupied_nodes)
            
            if path is not None:
                paths[i] = path
                
                # 将路径上的边和节点标记为已占用
                self._occupy_path_edges(path, occupied_edges)
                self._occupy_path_nodes(path, occupied_nodes)
        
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
            occupied_edges.add((edge_start.id, edge_end.id))
            # 如果是无向图，也添加反向边
            occupied_edges.add((edge_end.id, edge_start.id))
    
    def _occupy_path_nodes(self, path: List[Node], occupied_nodes: Set[str]):
        """
        将路径上的节点标记为已占用
        
        Args:
            path: 路径节点列表
            occupied_nodes: 已占用节点集合
        """
        for node in path:
            occupied_nodes.add(node.id)