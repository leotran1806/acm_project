import math
class Sensor:
    def __init__(self, robot, sense_range: float):
        self.robot = robot
        self.sense_range = sense_range
        
    def OFS_sensing(self, curPosX: int, curPosY: int, targetX: int, targetY: int, map) -> str:
        # L2 distance
        distance = math.sqrt((curPosX - targetX) ** 2 + (curPosY - targetY) ** 2)
        
        if distance > math.floor(self.sense_range):
            return "unknown"
        elif map.is_free(targetX, targetY):
                self.robot.freeCells.add((targetX, targetY))
                return "free"
        return "blocked"
    
    def LOS_sensing(self):
        return "unknown"
    
    def get_state(self, robot, targetX: int, targetY: int , metric: str = "OFS", map = None) -> str:
        if metric == "OFS":
            return self.OFS_sensing(robot.x, robot.y, targetX, targetY, map)
        elif metric == "LOS":
            return self.LOS_sensing()
        raise ValueError("Invalid metric!")
    
