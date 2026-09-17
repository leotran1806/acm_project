# print("--- BẮT ĐẦU CHẠY ---", flush=True)
# from environment.grid_map import Map
# from robot.robot import Robot
# from robot.sensor import Sensor
# from coverage.adaptive_motion import AdaptiveMotion
# from coverage.hole_detector import HoleDetector
# # from coverage.backtracking import check_backtrack_available, perform_backtracking
# from visualization.plotter import Plotter

# def main():
#     # 1. Tạo bản đồ
#     # Khởi tạo bản đồ 10x10 và viền xung quanh
#     map = Map(8, 8)

#     for y in range(8):
#         map.obstacleAdding(0, y)
#         map.obstacleAdding(7, y)
#     for x in range(8):
#         map.obstacleAdding(x, 0)
#         map.obstacleAdding(x, 7)

# # Bổ sung các vật cản bên trong (các vị trí có giá trị 1)
# # Lưu ý: Cú pháp obstacleAdding(x, y) với x là cột, y là dòng
#     map.obstacleAdding(2, 2)
#     map.obstacleAdding(2, 3)
#     map.obstacleAdding(2, 4)
#     # map.obstacleAdding(3, 3)
#     # map.obstacleAdding(3, 4)
#     map.obstacleAdding(2, 5)
#     map.obstacleAdding(3, 2)
#     map.obstacleAdding(3, 5)
#     map.obstacleAdding(4, 2)
#     map.obstacleAdding(5, 2)


#     map.obstacleAdding(3, 5)
#     map.obstacleAdding(4, 5)
#     map.obstacleAdding(5, 5)

#     map.obstacleAdding(5, 6)

#     # map.print_map()
#     # 2. Tạo robot
#     robot = Robot(1, 6, (0,-1)) # Robot bắt đầu tại (2,2) hướng về phía dương trục Ox
#     sensor = Sensor(robot, 4.0)
#     hole_detector = HoleDetector(map, robot, sensor)
#     # 3. Tạo AdaptiveMotion
#     adaptive_motion = AdaptiveMotion(map, robot, sensor)
#     t = 0
#     step = 0
#     print(f"Time = {t}:Robot begin at ({robot.x}, {robot.y}) | Direction: {robot.dir}")
#     while step < 100:
#         feasible_dir = adaptive_motion.find_feasible_direction()
#         if feasible_dir:
#             next_dir = adaptive_motion.dirDecide(feasible_dir)
#             if next_dir != 'F':
#                 holes = hole_detector.detect_and_verify_holes(False, next_dir)
#                 for hole in holes:
#                     print("Seed:", hole["seed"])
#                     print("Gate:", hole["gate"])
#                     print("Blocking cell:", hole["blocking_cell"])
#                     print("Hole cells:", hole["cells"])
#                     print("Is hole:", hole["is_hole"])
#             else:
#                 holes = hole_detector.detect_and_verify_holes(True, next_dir)
#                 for hole in holes:
#                     print("Candidates:", hole["candidate"])
#                     print("Gate:", hole["gate"])
#                     print("Blocking cell:", hole["blocking_cell"])
#                     print("Hole cells:", hole["cells"])
#                     print("Is hole:", hole["is_hole"])
#             if next_dir:
#                 adaptive_motion.straight_run(next_dir)
#                 t += 1
#                 print(f"Time = {t}: Robot moved to ({robot.x}, {robot.y}) | Direction: {robot.dir}")
            
#             # has_hole = detect_hole(robot, map, sensor)
#             # if has_hole:
#             #     pass
#         # else:
#         #     if check_backtrack_available():
#         #         perform_backtracking(robot, map)
#         #     else:
#         #         print("No feasible direction and no backtracking available. Stopping.")
#         #         break
#         step += 1
#         print("Mô phỏng hoàn tất. Đang vẽ biểu đồ...")
    
#     # THÊM DÒNG NÀY ĐỂ VẼ HÌNH TRƯỚC KHI KẾT THÚC
#     Plotter.show_path(map, robot)
# main()

print("--- BẮT ĐẦU CHẠY ACM-OFS ---", flush=True)

from environment.grid_map import Map
from robot.robot import Robot
from robot.sensor import Sensor
from coverage.adaptive_motion import AdaptiveMotion, HoleCoverage
from coverage.hole_detector import HoleDetector
from coverage.backtracking import Backtracking
from visualization.plotter import Plotter


def build_demo_map():
    """
    Tạo map 8x8 để minh họa:
        1. Hole coverage
        2. Global backtracking

    Tất cả ô bên trong ban đầu là free.
    Sau đó ta biến những ô không thuộc vùng làm việc thành obstacle.

    Tọa độ:
        +Ox: trái -> phải
        +Oy: trên -> dưới
    """

    map = Map(8, 8)

    # 1. Viền ngoài
    for y in range(8):
        map.obstacleAdding(0, y)
        map.obstacleAdding(7, y)

    for x in range(8):
        map.obstacleAdding(x, 0)
        map.obstacleAdding(x, 7)

    map.obstacleAdding(2, 2)
    map.obstacleAdding(2, 3)
    map.obstacleAdding(2, 4)
    map.obstacleAdding(2, 5)
    map.obstacleAdding(3, 2)
    map.obstacleAdding(3, 5)
    # map.obstacleAdding(4, 2)
    map.obstacleAdding(5, 2)
    # map.obstacleAdding(3, 5)
    # map.obstacleAdding(4, 5)
    map.obstacleAdding(5, 1)
    map.obstacleAdding(6, 1)
    map.obstacleAdding(6, 2)
    # map.obstacleAdding(6, 3)
    # map.obstacleAdding(6, 4)
    map.obstacleAdding(6, 5)
    map.obstacleAdding(6, 6)
    map.obstacleAdding(5, 5)
    map.obstacleAdding(5, 6)

    return map
def build_demo_map_2():
    """
    Tạo map 8x8 để minh họa:
        1. Hole coverage
        2. Global backtracking

    Tất cả ô bên trong ban đầu là free.
    Sau đó ta biến những ô không thuộc vùng làm việc thành obstacle.

    Tọa độ:
        +Ox: trái -> phải
        +Oy: trên -> dưới
    """

    map = Map(8, 8)

    # 1. Viền ngoài
    for y in range(8):
        map.obstacleAdding(0, y)
        map.obstacleAdding(7, y)

    for x in range(8):
        map.obstacleAdding(x, 0)
        map.obstacleAdding(x, 7)

    map.obstacleAdding(3, 1)
    

    return map

def print_robot_state(robot, t, prefix=""):
    print(
        f"{prefix}"
        f"Time = {t} | "
        f"Robot = ({robot.x}, {robot.y}) | "
        f"Direction = {robot.dir}"
    )


def main():
    # 1. TẠO MÔI TRƯỜNG
    grid_map = build_demo_map_2()

    print("\n--- MAP ---")
    grid_map.print_map()

    # 2. TẠO ROBOT
    robot = Robot(
        startX=1,
        startY=6,
        initialDir=(0, -1)
    )

    sensor = Sensor(
        robot,
        sense_range= 4.0
    )

    # 3. TẠO CÁC THÀNH PHẦN ACM
    hole_detector = HoleDetector(
        grid_map,
        robot,
        sensor
    )

    adaptive_motion = AdaptiveMotion(
        grid_map,
        robot,
        sensor
    )

    backtracking = Backtracking(
        grid_map,
        robot,
        sensor
    )

    hole_coverage = HoleCoverage(
        grid_map,
        robot,
        sensor,
        hole_detector,
        backtracking
    )

    # 4. KHỞI TẠO TRẠNG THÁI
    t = 0
    iteration = 0
    max_iterations = 100

    print()
    print_robot_state(
        robot,
        t,
        prefix="START: "
    )

    initial_feasible = adaptive_motion.find_feasible_direction()

    backtracking.initialize_start_pair(
        has_feasible_direction=bool(initial_feasible)
    )

    # 5. MAIN LOOP
    while iteration < max_iterations:
        iteration += 1

        print()
        print(f"========== ITERATION {iteration} ==========")

        feasible_dir = adaptive_motion.find_feasible_direction()
        print(f"Feasible directions: {feasible_dir}")

        if feasible_dir:
            next_dir = adaptive_motion.dirDecide(feasible_dir)
            print(f"Selected direction: {next_dir}")

            forward_available = 'F' in feasible_dir

            holes = hole_detector.detect_and_verify_holes(
                forward_available,
                next_dir
            )

            if holes:
                selected_hole = hole_detector.chooseHoles(holes)

                print("\n*** HOLE DETECTED ***")
                print(f"Candidate : {selected_hole['candidate']}")
                print(f"Gate      : {selected_hole['gate']}")
                print(f"Blocking  : {selected_hole['blocking_cell']}")
                print(f"H         : {selected_hole['cells']}")

                # Truyền giải nén các thành phần từ dict selected_hole 
                # để khớp với định nghĩa phương thức cover_hole trong ACM
                hole_result = hole_coverage.cover_hole(selected_hole)

                t = len(robot.path) - 1

                print("\n*** HOLE COVERAGE COMPLETED ***")
                print(f"Returned to q_resume : {hole_result['returned_to_qresume']}")
                print(f"q_resume exhausted   : {hole_result['qresume_exhausted']}")

                print_robot_state(robot, t)

                if hole_result["need_global_backtracking"]:
                    print("\n*** GLOBAL BACKTRACKING AFTER HOLE ***")

                    result = backtracking.backtrack()

                    if result is None:
                        print("No global backtracking path.")
                        break

                    t = len(robot.path) - 1

                    print(f"Backtracking point: {result['backtracking_point']}")
                    print(f"Entry cell: {result['entry_cell']}")
                    print(f"Theta* path: {result['path']}")

                    print_robot_state(robot, t)

                continue

            if next_dir is not None:
                adaptive_motion.straight_run(next_dir)

                t = len(robot.path) - 1

                backtracking.update_after_cover()

                print_robot_state(
                    robot,
                    t,
                    prefix="MOVE: "
                )

                print(f"L_t = {backtracking.Lt}")

        else:
            print("No feasible direct coverage.")

            if backtracking.Lt:
                print("\n*** GLOBAL BACKTRACKING ***")

                result = backtracking.backtrack()

                if result is None:
                    print("Backtracking failed.")
                    break

                t = len(robot.path) - 1

                print(f"Backtracking point: {result['backtracking_point']}")
                print(f"Entry cell: {result['entry_cell']}")
                print(f"Theta* path: {result['path']}")

                print_robot_state(
                    robot,
                    t,
                    prefix="BACKTRACK: "
                )

                print(f"L_t = {backtracking.Lt}")

            else:
                print("\nNo feasible direction and no backtracking pair.")
                break

    # 6. KẾT QUẢ
    print("\n========== SIMULATION END ==========")

    print_robot_state(
        robot,
        len(robot.path) - 1
    )

    print(f"Total path steps : {len(robot.path) - 1}")
    print(f"Covered cells    : {len(robot.covered)}")
    print(f"Backtracking L_t : {backtracking.Lt}")

    print("\nRobot path:")
    print(robot.path)

    # 7. VISUALIZATION
    print("\nMô phỏng hoàn tất. Đang vẽ biểu đồ...")

    Plotter.show_path(
        grid_map,
        robot
    )


if __name__ == "__main__":
    main()