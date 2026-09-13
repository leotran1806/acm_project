import math
class AdaptiveMotion:
    def __init__(self, map, robot, sensor):
        self.robot = robot
        self.map = map
        self.sensor = sensor
        self.isSweeping = False # Cờ để xác định xem robot có đang trong quá trình quét hay không
    def isCovered(self, targetX, targetY):
        return True if (targetX, targetY) in self.robot.covered else False
        
    def calculate_lt_helper(self, direction: str):
        dx, dy = self.robot.dir
        if direction == 'L':
            return (dy, -dx)
        elif direction == 'R':
            return (-dy, dx)
        elif direction == 'F':
            return (dx, dy)
        else:
            raise ValueError("Invalid direction!")
    
    def calculate_lt(self, direction: str):
        continuous_length = 0
        dx, dy = self.calculate_lt_helper(direction)
        for k in range(1, math.floor(self.sensor.sense_range) + 1):
            newX = self.robot.x + k * dx
            newY = self.robot.y + k * dy
            state = self.sensor.get_state(self.robot, newX, newY, metric="OFS", map=self.map)
            if state == "free" and not self.isCovered(newX, newY):
                continuous_length += 1
            else:
                break
        return continuous_length
    
    def find_feasible_direction(self) -> dict:
        directions = {}
        for d in ['F', 'L', 'R']:
            length = self.calculate_lt(d)
            if length > 0:
                directions[d] = length
        return directions
    
    def dirDecide(self, feasible_dir):
        if not feasible_dir:
            self.isSweeping = False
            return None
        # Vẫn giữ hướng hiện tại nếu có thể đi thẳng
        if self.isSweeping and'F' in feasible_dir and feasible_dir['F'] > 0:
            return 'F'
        
        # Nếu không thể đi thẳng, ưu tiên quay trái trước, sau đó quay phải
        best_dir = None
        max_val = -1
        for d in ['F', 'L', 'R']:
            if d in feasible_dir and feasible_dir[d] > max_val:
                max_val = feasible_dir[d]
                best_dir = d
                self.isSweeping = True
        return best_dir

    # def dirDecide(self, feasible_dirs: dict) -> str:
    #     if not feasible_dirs:
    #         self.isSweeping = False # Không còn đường, tắt cờ
    #         return None
            
    #     # 1. ƯU TIÊN DUY TRÌ HƯỚNG: 
    #     # Nếu đang trong đà đi thẳng (is_sweeping = True) VÀ hướng F vẫn còn ô trống
    #     # -> Bắt buộc đi F, KHÔNG tính toán max() để tránh bị rẽ ngang.
    #     if self.isSweeping and 'F' in feasible_dirs and feasible_dirs['F'] > 0:
    #         return 'F'
            
    #     # 2. ĐIỂM QUYẾT ĐỊNH (Xuất phát hoặc F bị chặn): 
    #     # Tìm hướng có bề mặt bao phủ dài nhất
    #     max_length = max(feasible_dirs.values())
    #     best_dirs = [d for d, length in feasible_dirs.items() if length == max_length]
        
    #     # Áp dụng Tie-breaker: F > L > R
    #     for priority_dir in ['F', 'L', 'R']:
    #         if priority_dir in best_dirs:
    #             # Robot chốt hướng mới -> Bật cờ khóa hướng cho các bước tiếp theo
    #             self.isSweeping = True 
    #             return priority_dir
                
    #     return None

    def straight_run(self, direction: str):
        # Turn chỉ khi direction là "L" hoặc "R"
        self.robot.rotate(direction)
        dx, dy = self.robot.dir
        newX = self.robot.x + dx
        newY = self.robot.y + dy
        self.robot.move(newX, newY)
        