class Robot:
    # q_t = [x_t, y_t, Dir_t], hướng mặc định là chiều dương trục Ox
    def __init__(self, startX: int, startY: int, initialDir: tuple = (1, 0)):
        self.x = startX
        self.y = startY
        self.dir = initialDir
        # C_free:
        self.freeCells = set()
        # C_covered:
        self.covered = set()
        self.covered.add((startX, startY))
        # Path:
        self.path = [(startX, startY)]
    
    def move(self, newX: int, newY: int):
        self.x = newX
        self.y = newY
        self.covered.add((newX, newY))
        self.path.append((newX, newY))
        
    def rotate(self, newDir: str):
        hx, hy = self.dir
        if newDir == 'L':
            self.dir = (hy, -hx)
        elif newDir == 'R':
            self.dir = (-hy, hx)
        elif newDir == 'F':
            return
        else:
            raise ValueError("Invalid rotation direction! Use 'L' or 'R'.")