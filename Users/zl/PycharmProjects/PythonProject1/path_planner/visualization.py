"""
路径可视化模块
"""

import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib import rcParams
from typing import List, Optional, Tuple
from .graph import Node

# 设置中文字体支持
rcParams['font.sans-serif'] = ['PingFang HK', 'Hiragino Sans GB', 'STHeiti', 'SimHei', 'Noto Sans CJK SC']
rcParams['axes.unicode_minus'] = False


class PathVisualizer:
    """路径可视化器"""

    def __init__(self, grid_size: Tuple[int, int] = (3, 3), grid_offset: Tuple[int, int] = (0, 0)):
        """
        初始化可视化器
        
        Args:
            grid_size: 网格大小 (width, height)
            grid_offset: 网格偏移量 (x_offset, y_offset)
        """
        self.grid_width, self.grid_height = grid_size
        self.grid_offset_x, self.grid_offset_y = grid_offset
        self.fig, self.ax = plt.subplots(1, 1, figsize=(10, 10))
        self.ax.set_aspect('equal')

    @classmethod
    def from_bounds(cls, min_x: int, max_x: int, min_y: int, max_y: int):
        """
        根据坐标边界创建可视化器
        
        Args:
            min_x: 最小x坐标
            max_x: 最大x坐标
            min_y: 最小y坐标
            max_y: 最大y坐标
        """
        width = max_x - min_x + 1
        height = max_y - min_y + 1
        instance = cls(grid_size=(width, height), grid_offset=(min_x, min_y))
        return instance

    def draw_grid(self):
        """绘制网格"""
        # 绘制水平线
        for y in range(self.grid_offset_y, self.grid_offset_y + self.grid_height + 1):
            self.ax.plot([self.grid_offset_x, self.grid_offset_x + self.grid_width], 
                         [y, y], 'k-', linewidth=0.5, alpha=0.3)

        # 绘制垂直线
        for x in range(self.grid_offset_x, self.grid_offset_x + self.grid_width + 1):
            self.ax.plot([x, x], 
                         [self.grid_offset_y, self.grid_offset_y + self.grid_height], 
                         'k-', linewidth=0.5, alpha=0.3)

    def draw_nodes(self, nodes: List[Node], color='blue', marker='o', s=100, alpha=0.7):
        """
        绘制节点
        
        Args:
            nodes: 节点列表
            color: 颜色
            marker: 标记样式
            s: 大小
            alpha: 透明度
        """
        if nodes:
            x_coords = [node.x for node in nodes]
            y_coords = [node.y for node in nodes]
            self.ax.scatter(x_coords, y_coords, c=color, marker=marker, s=s, zorder=2, alpha=alpha)

    def draw_obstacles(self, obstacles: List[Node]):
        """
        绘制障碍物
        
        Args:
            obstacles: 障碍物节点列表
        """
        for obstacle in obstacles:
            rect = patches.Rectangle(
                (obstacle.x - 0.5, obstacle.y - 0.5), 1, 1,
                linewidth=1, edgecolor='black', facecolor='gray', alpha=0.7
            )
            self.ax.add_patch(rect)

    def draw_path(self, path: Optional[List[Node]], color='blue', linewidth=3):
        """
        绘制路径
        
        Args:
            path: 路径节点列表
            color: 路径颜色
            linewidth: 线宽
        """
        if path is None or len(path) < 2:
            return

        # 绘制路径线段
        for i in range(len(path) - 1):
            start = path[i]
            end = path[i + 1]
            self.ax.plot([start.x, end.x], [start.y, end.y], 
                         color=color, linewidth=linewidth, zorder=1)

        # 添加箭头表示方向
        for i in range(1, len(path), max(1, len(path) // 3)):  # 每隔几个点添加一个箭头
            start = path[i-1]
            end = path[i]
            self.ax.annotate('', xy=(end.x, end.y), xytext=(start.x, start.y),
                             arrowprops=dict(arrowstyle="->", color=color, lw=linewidth/2),
                             zorder=1)

    def draw_start_goal(self, start: Node, goal: Node):
        """
        绘制起始点和目标点
        
        Args:
            start: 起始点
            goal: 目标点
        """
        # 绘制起始点（绿色方块）
        self.ax.scatter([start.x], [start.y], c='green', marker='s', s=200, zorder=3, label='起点', edgecolors='black')
        
        # 绘制目标点（红色三角形）
        self.ax.scatter([goal.x], [goal.y], c='red', marker='^', s=200, zorder=3, label='终点', edgecolors='black')

    def visualize_paths(self, paths: List[Optional[List[Node]]], 
                       starts: List[Node], 
                       goals: List[Node],
                       title: str = "路径规划结果"):
        """
        可视化多条路径
        
        Args:
            paths: 路径列表
            starts: 起始点列表
            goals: 目标点列表
            title: 图标题
        """
        # 清空图形
        self.ax.clear()
        
        # 绘制网格
        self.draw_grid()
        
        # 定义颜色列表
        colors = ['blue', 'orange', 'purple', 'brown', 'pink', 'gray', 'olive', 'cyan', 'yellow', 'lime']
        
        # 绘制每条路径
        for i, (path, start, goal) in enumerate(zip(paths, starts, goals)):
            color = colors[i % len(colors)]
            
            # 绘制路径
            self.draw_path(path, color=color)
            
            # 绘制起始点和目标点（只在第一条路径时绘制，避免重复）
            if i == 0:
                self.draw_start_goal(start, goal)
            else:
                # 其他路径的起始点和目标点用不同标记
                self.ax.scatter([start.x], [start.y], c=color, marker='s', s=150, zorder=3, edgecolors='black')
                self.ax.scatter([goal.x], [goal.y], c=color, marker='^', s=150, zorder=3, edgecolors='black')
            
            # 绘制路径上的节点
            if path:
                self.draw_nodes(path, color=color)

        # 设置图形属性
        self.ax.set_xlim(self.grid_offset_x - 0.5, self.grid_offset_x + self.grid_width - 0.5)
        self.ax.set_ylim(self.grid_offset_y - 0.5, self.grid_offset_y + self.grid_height - 0.5)
        self.ax.set_title(title, fontsize=16)
        self.ax.invert_yaxis()  # 使y轴正向朝下，符合网格坐标习惯
        self.ax.grid(False)
        
        # 添加图例
        self.ax.legend()
        
        plt.tight_layout()

    @staticmethod
    def show():
        """显示图形"""
        plt.show()

    @staticmethod
    def save(filename: str):
        """
        保存图形到文件

        Args:
            filename: 文件名
        """
        plt.savefig(filename, dpi=300, bbox_inches='tight')