"""
主程序入口
"""

from path_planner.visualization import PathVisualizer
from path_planner import get_user_coordinates, PriorityPathPlanner
from path_planner.graph import Graph, Node
import matplotlib.pyplot as plt


def create_grid_graph(min_x: int, max_x: int, min_y: int, max_y: int) -> Graph:
    """
    创建网格图
    Args:
        min_x: 最小x坐标
        max_x: 最大x坐标
        min_y: 最小y坐标
        max_y: 最大y坐标
    Returns:
        网格图
    """
    graph = Graph()
    
    # 添加节点
    for x in range(min_x, max_x + 1):
        for y in range(min_y, max_y + 1):
            graph.add_node(Node(x, y))
    
    # 添加边
    for x in range(min_x, max_x + 1):
        for y in range(min_y, max_y + 1):
            current = graph.nodes[f"{x},{y}"]
            # 连接右边的节点
            if x < max_x:
                right = graph.nodes[f"{x+1},{y}"]
                graph.add_edge(current, right, 1.0)
            # 连接下边的节点
            if y < max_y:
                down = graph.nodes[f"{x},{y+1}"]
                graph.add_edge(current, down, 1.0)
    
    return graph


def main():
    """主函数"""
    # 获取用户坐标点
    nodes = get_user_coordinates()
    
    # 计算坐标范围
    x_coords = [node.x for node in nodes]
    y_coords = [node.y for node in nodes]
    
    min_x, max_x = min(x_coords), max(x_coords)
    min_y, max_y = min(y_coords), max(y_coords)
    
    # 添加一些边距
    margin = 2
    min_x -= margin
    max_x += margin
    min_y -= margin
    max_y += margin
    
    # 确保坐标为整数
    min_x, max_x = int(min_x), int(max_x)
    min_y, max_y = int(min_y), int(max_y)
    
    # 创建网格图
    graph = create_grid_graph(min_x, max_x, min_y, max_y)
    
    # 创建优先级路径规划器
    planner = PriorityPathPlanner(graph)
    
    # 为了演示，我们使用前几个节点作为起始点和目标点
    # 实际使用时可以根据需要选择节点
    if len(nodes) >= 4:
        start_points = [nodes[0], nodes[2]]
        target_points = [nodes[1], nodes[3]]
    else:
        start_points = [nodes[0]]
        target_points = [nodes[-1]]
    
    # 使用优先级路径规划器规划路径
    paths = planner.plan_priority_paths(start_points, target_points)
    
    # 创建可视化器
    visualizer = PathVisualizer.from_bounds(min_x, max_x, min_y, max_y)
    
    # 可视化路径
    visualizer.visualize_paths(paths, start_points, target_points, "优先级路径规划结果")
    visualizer.show()


if __name__ == "__main__":
    main()