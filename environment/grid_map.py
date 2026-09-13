import numpy as np
class Map:
    def __init__(self, rows: int, cols: int):
        self.rows = rows
        self.cols = cols
        self.gridMap = np.zeros((rows, cols))
    def obstacleAdding(self, r: int, c: int):
        if 0 <= r < self.rows and 0 <= c < self.cols:
            self.gridMap[r, c] = 1
        else:
            raise IndexError("Position out of map!")
    def is_free(self, r: int, c: int):
        if 0 <= r < self.rows and 0 <= c < self.cols:
            if self.gridMap[r, c] == 0:
                return True
            else: 
                return False
        else:
            raise IndexError("Position out of map!")