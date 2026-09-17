# import matplotlib.pyplot as plt
# import matplotlib.patches as patches
# import numpy as np

# class Plotter:
#     @staticmethod
#     def show_path(grid_map, robot):
#         fig, ax = plt.subplots(figsize=(8, 8))
        
#         # 1. Vẽ ô vật cản (Màu đen)
#         for y in range(grid_map.rows):
#             for x in range(grid_map.cols):
#                 if not grid_map.is_free(x, y):
#                     rect = patches.Rectangle((x - 0.5, y - 0.5), 1, 1, facecolor='black')
#                     ax.add_patch(rect)
        
#         # 2. Vẽ quỹ đạo di chuyển kèm mũi tên
#         if len(robot.path) > 1:
#             xs = [p[0] for p in robot.path]
#             ys = [p[1] for p in robot.path]
            
#             # Duyệt qua các bước đi và vẽ mũi tên từ bước i sang bước i+1
#             for i in range(len(robot.path) - 1):
#                 x1, y1 = robot.path[i]
#                 x2, y2 = robot.path[i+1]
                
#                 ax.annotate(
#                     '', 
#                     xy=(x2, y2),        # Điểm đầu mũi tên (ô tiếp theo)
#                     xytext=(x1, y1),    # Điểm gốc mũi tên (ô hiện tại)
#                     arrowprops=dict(
#                         arrowstyle='->',       # Kiểu mũi tên
#                         color='dodgerblue',    # Màu mũi tên
#                         lw=2,                  # Độ dày đường nối
#                         mutation_scale=15      # Kích thước đầu mũi tên
#                     )
#                 )
            
#             # Đánh dấu điểm Bắt đầu (Xanh lá) và Điểm hiện tại (Đỏ)
#             ax.plot(xs[0], ys[0], marker='o', color='green', markersize=10, label='Start')
#             ax.plot(xs[-1], ys[-1], marker='X', color='red', markersize=10, label='Current/End')

#         # 3. Định dạng lưới
#         ax.set_xticks(np.arange(-0.5, grid_map.cols, 1))
#         ax.set_yticks(np.arange(-0.5, grid_map.rows, 1))
#         ax.set_xticklabels([])
#         ax.set_yticklabels([])
#         ax.grid(True, color='gray', linestyle='--', linewidth=0.5)
        
#         # Đảo ngược trục Y để (0,0) nằm ở góc trên bên trái
#         ax.set_xlim(-0.5, grid_map.cols - 0.5)
#         ax.set_ylim(grid_map.rows - 0.5, -0.5)
        
#         ax.set_aspect('equal')
#         plt.title('ACM Algorithm - Coverage Path with Direction')
#         plt.show()
# import matplotlib.pyplot as plt

# class Plotter:
#     @staticmethod
#     def show_path(environment, robot, save_path=None):
#         fig, ax = plt.subplots(figsize=(9, 9))
#         ax.set_xlim(-0.5, environment.cols - 0.5)
#         ax.set_ylim(environment.rows - 0.5, -0.5)
#         ax.set_aspect('equal')

#         # Draw the real map only for visualization. The ACM decision modules never receive
#         # this full map; only the Sensor can query the environment oracle.
#         for y in range(environment.rows):
#             for x in range(environment.cols):
#                 if environment.is_obstacle(x, y):
#                     ax.add_patch(plt.Rectangle((x-0.5, y-0.5), 1, 1, color='black'))

#         xs = [p[0] for p in robot.path]
#         ys = [p[1] for p in robot.path]
#         ax.plot(xs, ys, linewidth=1.8, marker='o', markersize=2.5, color='tab:blue')
#         ax.scatter([robot.path[0][0]], [robot.path[0][1]], s=80, color='tab:green', label='Start')
#         ax.scatter([robot.path[-1][0]], [robot.path[-1][1]], s=80, color='tab:red', label='End')

#         ax.set_xticks(range(environment.cols))
#         ax.set_yticks(range(environment.rows))
#         ax.grid(True, linewidth=0.5)
#         ax.legend()
#         ax.set_title('ACM Online Complete Coverage')
#         plt.tight_layout()
#         if save_path:
#             plt.savefig(save_path, dpi=180, bbox_inches="tight")
#         plt.show()
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.lines import Line2D
import numpy as np

class Plotter:
    @staticmethod
    def show_path(grid_map, robot, hole_events=None, save_path=None):
        fig, ax = plt.subplots(figsize=(8, 8))

        # 1. Vẽ ô vật cản (Màu đen)
        for y in range(grid_map.rows):
            for x in range(grid_map.cols):
                if not grid_map.is_free(x, y):
                    rect = patches.Rectangle((x - 0.5, y - 0.5), 1, 1, facecolor='black')
                    ax.add_patch(rect)

        # Định nghĩa màu sắc cho từng loại bước đi
        color_forward = 'dodgerblue'    # Đường phủ mới
        color_backtrack = 'darkorange'  # Đường đi quay lùi
        color_hole = 'purple'           # Đường xử lý hole

        # Chuyển danh sách hole_events thành set tọa độ để tra cứu O(1)
        hole_set = set()
        if hole_events:
            for item in hole_events:
                if isinstance(item, (tuple, list)):
                    hole_set.add(tuple(item))
                elif hasattr(item, 'position'):
                    hole_set.add(tuple(item.position))
                elif hasattr(item, 'coord'):
                    hole_set.add(tuple(item.coord))

        # 2. Vẽ quỹ đạo di chuyển kèm mũi tên phân loại màu
        if len(robot.path) > 1:
            xs = [p[0] for p in robot.path]
            ys = [p[1] for p in robot.path]

            visited = set()
            visited.add(robot.path[0])

            # Duyệt qua các bước đi và vẽ mũi tên từ bước i sang bước i+1
            for i in range(len(robot.path) - 1):
                p1 = robot.path[i]
                p2 = robot.path[i + 1]

                if p1 == p2:
                    continue

                # Phân loại trạng thái bước đi
                is_hole_step = (p1 in hole_set) or (p2 in hole_set)
                is_backtrack_step = (p2 in visited) and not is_hole_step

                if is_hole_step:
                    color = color_hole
                elif is_backtrack_step:
                    color = color_backtrack
                else:
                    color = color_forward

                ax.annotate(
                    '', 
                    xy=p2,             # Điểm đầu mũi tên (ô tiếp theo)
                    xytext=p1,         # Điểm gốc mũi tên (ô hiện tại)
                    arrowprops=dict(
                        arrowstyle='->',       # Kiểu mũi tên
                        color=color,           # Màu sắc theo loại bước đi
                        lw=2,                  # Độ dày đường nối
                        mutation_scale=15      # Kích thước đầu mũi tên
                    )
                )

                if not is_backtrack_step and not is_hole_step:
                    visited.add(p2)

            # Đánh dấu điểm Bắt đầu (Xanh lá) và Điểm hiện tại (Đỏ)
            ax.plot(xs[0], ys[0], marker='o', color='green', markersize=10)
            ax.plot(xs[-1], ys[-1], marker='X', color='red', markersize=10)

        # 3. Tạo chú thích (Legend) phân biệt các màu đường đi
        legend_elements = [
            Line2D([0], [0], color=color_forward, lw=2, label='Coverage Path'),
            # Line2D([0], [0], color=color_backtrack, lw=2, label='Backtrack Path'),
            Line2D([0], [0], color=color_hole, lw=2, label='Hole Handling Path'),
            Line2D([0], [0], marker='o', color='w', markerfacecolor='green', markersize=10, label='Start'),
            Line2D([0], [0], marker='X', color='w', markerfacecolor='red', markersize=10, label='Current/End')
        ]
        ax.legend(handles=legend_elements, loc='upper right')

        # 4. Định dạng lưới
        ax.set_xticks(np.arange(-0.5, grid_map.cols, 1))
        ax.set_yticks(np.arange(-0.5, grid_map.rows, 1))
        ax.set_xticklabels([])
        ax.set_yticklabels([])
        ax.grid(True, color='gray', linestyle='--', linewidth=0.5)

        # Đảo ngược trục Y để (0,0) nằm ở góc trên bên trái
        ax.set_xlim(-0.5, grid_map.cols - 0.5)
        ax.set_ylim(grid_map.rows - 0.5, -0.5)

        ax.set_aspect('equal')
        plt.title('ACM Algorithm - Coverage, Backtrack & Hole Handling Paths')
        
        if save_path:
            plt.savefig(save_path, dpi=180, bbox_inches="tight")
        plt.show()