print("--- BẮT ĐẦU CHẠY ---", flush=True)
from environment.grid_map import Map
from robot.robot import Robot
from robot.sensor import Sensor
from coverage.adaptive_motion import AdaptiveMotion
from coverage.hole_detector import detect_hole
from coverage.backtracking import check_backtrack_available, perform_backtracking
from visualization.plotter import Plotter

def main():
    # 1. Tạo bản đồ
    map = Map(10, 10) # Tạo một bản đồ 10x10
    for x in range(10):
        map.obstacleAdding(x, 0)
        map.obstacleAdding(x, 9)
    for y in range(10):
        map.obstacleAdding(0, y)
        map.obstacleAdding(9, y)
    map.obstacleAdding(3, 1)
    map.obstacleAdding(3,2)
    map.obstacleAdding(1, 6)
    map.obstacleAdding(2, 1)
    map.print_map()
    # 2. Tạo robot
    robot = Robot(1, 1, (0,1)) # Robot bắt đầu tại (0,0) hướng về phía dương trục Ox
    sensor = Sensor(4.0)
    
    # 3. Tạo AdaptiveMotion
    adaptive_motion = AdaptiveMotion(map, robot, sensor)
    t = 0
    step = 0
    print(f"Time = {t}:Robot begin at ({robot.x}, {robot.y}) | Direction: {robot.dir}")
    while step < 100:
        feasible_dir = adaptive_motion.find_feasible_direction()
        if feasible_dir:
            next_dir = adaptive_motion.dirDecide(feasible_dir)
            if next_dir:
                adaptive_motion.straight_run(next_dir)
                t += 1
                print(f"Time = {t}: Robot moved to ({robot.x}, {robot.y}) | Direction: {robot.dir}")
            has_hole = detect_hole(robot, map, sensor)
            if has_hole:
                pass
        else:
            if check_backtrack_available():
                perform_backtracking(robot, map)
            else:
                print("No feasible direction and no backtracking available. Stopping.")
                break
        step += 1
        print("Mô phỏng hoàn tất. Đang vẽ biểu đồ...")
    
    # THÊM DÒNG NÀY ĐỂ VẼ HÌNH TRƯỚC KHI KẾT THÚC
    Plotter.show_path(map, robot)
main()