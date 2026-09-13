import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np

class Plotter:
    @staticmethod
    def show_path(grid_map, robot):
        fig, ax = plt.subplots(figsize=(8, 8))
        
        # 1. Vẽ ô vật cản (Màu đen)
        for y in range(grid_map.rows):
            for x in range(grid_map.cols):
                if not grid_map.is_free(x, y):
                    rect = patches.Rectangle((x - 0.5, y - 0.5), 1, 1, facecolor='black')
                    ax.add_patch(rect)
        
        # 2. Vẽ quỹ đạo di chuyển kèm mũi tên
        if len(robot.path) > 1:
            xs = [p[0] for p in robot.path]
            ys = [p[1] for p in robot.path]
            
            # Duyệt qua các bước đi và vẽ mũi tên từ bước i sang bước i+1
            for i in range(len(robot.path) - 1):
                x1, y1 = robot.path[i]
                x2, y2 = robot.path[i+1]
                
                ax.annotate(
                    '', 
                    xy=(x2, y2),        # Điểm đầu mũi tên (ô tiếp theo)
                    xytext=(x1, y1),    # Điểm gốc mũi tên (ô hiện tại)
                    arrowprops=dict(
                        arrowstyle='->',       # Kiểu mũi tên
                        color='dodgerblue',    # Màu mũi tên
                        lw=2,                  # Độ dày đường nối
                        mutation_scale=15      # Kích thước đầu mũi tên
                    )
                )
            
            # Đánh dấu điểm Bắt đầu (Xanh lá) và Điểm hiện tại (Đỏ)
            ax.plot(xs[0], ys[0], marker='o', color='green', markersize=10, label='Start')
            ax.plot(xs[-1], ys[-1], marker='X', color='red', markersize=10, label='Current/End')

        # 3. Định dạng lưới
        ax.set_xticks(np.arange(-0.5, grid_map.cols, 1))
        ax.set_yticks(np.arange(-0.5, grid_map.rows, 1))
        ax.set_xticklabels([])
        ax.set_yticklabels([])
        ax.grid(True, color='gray', linestyle='--', linewidth=0.5)
        
        # Đảo ngược trục Y để (0,0) nằm ở góc trên bên trái
        ax.set_xlim(-0.5, grid_map.cols - 0.5)
        ax.set_ylim(grid_map.rows - 0.5, -0.5)
        
        ax.set_aspect('equal')
        plt.title('ACM Algorithm - Coverage Path with Direction')
        plt.show()