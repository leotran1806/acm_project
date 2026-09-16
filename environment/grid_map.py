import numpy as np
class Map:
    def __init__(self, rows: int, cols: int):
        self.rows = rows
        self.cols = cols
        self.gridMap = np.zeros((rows, cols))
    
    # có phép chuyển đổi từ tọa độ (r, c) sang (x, y) trong hệ trục Oxy cho thuật toán
    def obstacleAdding(self, x: int, y: int):
        if 0 <= x < self.cols and 0 <= y < self.rows:
            self.gridMap[y, x] = 1
        else:
            raise IndexError("Position out of map!")
        
    def is_free(self, x: int, y: int):
        if 0 <= x < self.cols and 0 <= y < self.rows:
            if self.gridMap[y, x] == 0:
                return True
        return False
    
    def inMap(self, x: int, y: int):
        return 0 <= x < self.cols and 0 <= y < self.rows
        
    def print_map(self):
        print("Grid Map:")
        for row in range(self.rows):
            for col in range(self.cols):
                print(int(self.gridMap[row, col]), end=" ")
            print()