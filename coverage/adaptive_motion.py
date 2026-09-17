import math
from collections import deque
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


    def straight_run(self, direction: str):
        # Turn chỉ khi direction là "L" hoặc "R"
        self.robot.rotate(direction)
        dx, dy = self.robot.dir
        newX = self.robot.x + dx
        newY = self.robot.y + dy
        self.robot.move(newX, newY)
        
    # ============================================================
    # §4.4.4 - Adaptive coverage nhưng chỉ được phép hoạt động
    # trên các ô FREE-UNCOVERED thuộc hole H.
    # ============================================================

    def calculate_lt_in_region(
        self,
        direction: str,
        region: set[tuple[int, int]]
    ) -> int:
        continuous_length = 0

        dx, dy = self.calculate_lt_helper(direction)

        for k in range(1, math.floor(self.sensor.sense_range) + 1):
            newX = self.robot.x + k * dx
            newY = self.robot.y + k * dy
            cell = (newX, newY)

            # Không được đi ra ngoài H hoặc đi vào ô đã phủ.
            if cell not in region or self.isCovered(newX, newY):
                break

            state = self.sensor.get_state(
                self.robot,
                newX,
                newY,
                metric="OFS",
                map=self.map
            )

            if state == "free":
                continuous_length += 1
            else:
                break

        return continuous_length

    def find_feasible_direction_in_region(
        self,
        region: set[tuple[int, int]]
    ) -> dict:
        directions = {}

        for direction in ['F', 'L', 'R']:
            length = self.calculate_lt_in_region(
                direction,
                region
            )

            if length > 0:
                directions[direction] = length

        return directions

    def straight_run_in_region(
        self,
        direction: str,
        region: set[tuple[int, int]]
    ):
        """
        §4.4.4:
        Thực hiện một bước bao phủ trực tiếp bên trong H.
        """

        self.robot.rotate(direction)

        dx, dy = self.robot.dir
        newX = self.robot.x + dx
        newY = self.robot.y + dy

        newCell = (newX, newY)

        if newCell not in region:
            raise RuntimeError(
                "Hole coverage tried to leave H."
            )

        if self.isCovered(newX, newY):
            raise RuntimeError(
                "Hole coverage tried to enter a covered cell."
            )

        state = self.sensor.get_state(
            self.robot,
            newX,
            newY,
            metric="OFS",
            map=self.map
        )

        if state != "free":
            raise RuntimeError(
                "Hole coverage tried to enter a non-free cell."
            )

        self.robot.move(newX, newY)

        return newCell
        
class HoleCoverage:
    # """
    # §4.4.4 - Bao phủ hole.

    # Local backtracking bên trong H được giữ riêng,
    # không đưa vào L_t của quá trình bao phủ chính.
    # """

    def __init__(
        self,
        map,
        robot,
        sensor,
        hole_detector,
        backtracking
    ):
        self.map = map
        self.robot = robot
        self.sensor = sensor
        self.hole_detector = hole_detector
        self.backtracking = backtracking

        # Tạo AdaptiveMotion riêng cho H.
        # isSweeping của quá trình hole không làm ảnh hưởng
        # đến isSweeping của quá trình bao phủ chính.
        self.local_motion = AdaptiveMotion(
            map,
            robot,
            sensor
        )

    # ============================================================
    # Các hàm hình học tương đối
    # ============================================================

    def _direction_vector(
        self,
        heading: tuple[int, int],
        direction: str
    ) -> tuple[int, int]:

        dx, dy = heading

        if direction == 'F':
            return (dx, dy)

        if direction == 'L':
            return (dy, -dx)

        if direction == 'R':
            return (-dy, dx)

        if direction == 'B':
            return (-dx, -dy)

        raise ValueError(
            f"Unsupported direction: {direction}"
        )

    def _relative_neighbor(
        self,
        pos: tuple[int, int],
        heading: tuple[int, int],
        direction: str
    ) -> tuple[int, int]:

        dx, dy = self._direction_vector(
            heading,
            direction
        )

        return (
            pos[0] + dx,
            pos[1] + dy
        )

    def _set_heading_to(
        self,
        target_dir: tuple[int, int]
    ):
        """
        Robot.rotate() chỉ hỗ trợ L/R.
        Vì vậy nếu cần quay 180° thì quay L hai lần.
        """

        # target_dir = tuple(target_dir)

        if target_dir == self.robot.dir:
            return

        left = (
            self.robot.dir[1],
            -self.robot.dir[0]
        )

        if target_dir == left:
            self.robot.rotate('L')
            return

        right = (
            -self.robot.dir[1],
            self.robot.dir[0]
        )

        if target_dir == right:
            self.robot.rotate('R')
            return

        back = (
            -self.robot.dir[0],
            -self.robot.dir[1]
        )

        if target_dir == back:
            self.robot.rotate('L')
            self.robot.rotate('L')
            return

        raise ValueError(
            "Target heading must be a cardinal grid direction."
        )

    def _move_one_step_to(
        self,
        target: tuple[int, int]
    ):
        """
        Dùng cho bước q_resume -> c_entry_s.
        c_entry_s phải là ô N4 của q_resume.
        """

        current = (
            self.robot.x,
            self.robot.y
        )

        dx = target[0] - current[0]
        dy = target[1] - current[1]

        if (dx, dy) not in {
            (1, 0),
            (-1, 0),
            (0, 1),
            (0, -1)
        }:
            raise RuntimeError(
                f"{target} is not N4-neighbor of {current}."
            )

        self._set_heading_to((dx, dy))
        self.robot.move(*target)

    # ============================================================
    # §4.4.4 - Lưu q_resume
    # ============================================================

    def _snapshot_qresume(
        self,
        position: tuple[int, int],
        heading: tuple[int, int]
    ) -> dict:
        """
        q_resume = vị trí + heading.

        Đồng thời lưu trạng thái quan sát F/L/R tại q_resume.
        Điều này giúp kiểm tra q_resume exhausted sau khi H hoàn tất
        mà không cần tạo một global map mới.
        """

        observed = {}

        for direction in ['F', 'L', 'R']:
            cell = self._relative_neighbor(
                position,
                heading,
                direction
            )

            x, y = cell

            if not self.map.inMap(x, y):
                observed[direction] = "blocked"
            else:
                observed[direction] = (
                    self.sensor.OFS_sensing(
                        position[0],
                        position[1],
                        x,
                        y,
                        self.map
                    )
                )

        return {
            "position": position,
            "heading": heading,
            "observed": observed
        }

    # ============================================================
    # §4.4.4 - Điều kiện (26), Eq. (27), Eq. (28)
    # ============================================================

    def _prepare_entry(
        self,
        hole: dict
    ):
        """
        Xác định:
            c_entry_s
            q_resume

        Theo đúng điều kiện (26)-(28).
        """

        candidate = hole["candidate"]
        gate = hole["gate"]

        i_delta = len(gate)

        current = (
            self.robot.x,
            self.robot.y
        )

        current_heading = self.robot.dir

        fx, fy = self._direction_vector(
            current_heading,
            'F'
        )

        # c_t + i_delta F
        after_gate = (
            current[0] + i_delta * fx,
            current[1] + i_delta * fy
        )

        # --------------------------------------------------------
        # Eq. (26):
        #
        # i_delta > 1
        # l_t(F) = i_delta - 1
        # c_t + i_delta F là blocking cell
        # --------------------------------------------------------

        condition_26 = (
            i_delta > 1
            and
            self.local_motion.calculate_lt('F')
            == i_delta - 1
            and
            self.hole_detector.is_blocked(
                after_gate
            )
        )

        if condition_26:

            # ----------------------------------------------------
            # Eq. (27)
            #
            # tiếp tục đi:
            # c_t + kF
            # k = 1,...,i_delta-1
            # ----------------------------------------------------

            for _ in range(i_delta):
                self.local_motion.straight_run('F')

            qresume_position = (
                self.robot.x,
                self.robot.y
            )

            qresume_heading = self.robot.dir

            # Eq. (28)
            entry = (
                candidate[0]
                + (i_delta - 1) * fx,

                candidate[1]
                + (i_delta - 1) * fy
            )

        else:

            # ----------------------------------------------------
            # Trường hợp điều kiện (26) không thỏa mãn:
            #
            # c_entry_s = c_s
            # q_resume = cấu hình tại thời điểm phát hiện hole
            # ----------------------------------------------------

            qresume_position = current
            qresume_heading = current_heading

            entry = candidate

        qresume = self._snapshot_qresume(
            qresume_position,
            qresume_heading
        )

        return entry, qresume

    # ============================================================
    # §4.4.4 - Local backtracking
    # ============================================================

    def _record_local_pairs(
        self,
        local_pairs,
        hole_cells
    ):
        """
        Các pair phát hiện trong H chỉ nằm trong local_pairs.
        KHÔNG thêm vào self.backtracking.Lt.
        """

        current = (
            self.robot.x,
            self.robot.y
        )

        new_pairs = self.backtracking.detect_pairs_at(
            current,
            region=hole_cells
        )

        for pair in new_pairs:
            if pair not in local_pairs:
                local_pairs.append(pair)

    def _remove_local_covered_pairs(
        self,
        local_pairs
    ):
        """
        Nếu c_u đã được bao phủ thì pair tương ứng không còn cần thiết.
        """

        local_pairs[:] = [
            pair
            for pair in local_pairs
            if pair[1] not in self.robot.covered
        ]

    def _local_backtrack(
        self,
        local_pairs,
        hole_cells
    ):
        """
        §4.4.4:
        Khi H còn ô chưa bao phủ nhưng không còn hướng
        bao phủ trực tiếp khả thi -> local backtracking.
        """

        choice = self.backtracking.select_local_pair(
            local_pairs,
            hole_cells
        )

        if choice is None:
            return False

        cb, cu = choice["pair"]
        path = choice["path"]

        # Chỉ đi qua các ô đã phủ thuộc H.
        for cell in path[1:]:
            self.robot.move(*cell)

        # Sau đó đi vào ô c_u chưa được phủ.
        self._move_one_step_to(cu)

        # §4.4.4:
        # c_u vừa được phủ -> xóa pair global có c_u này.
        #
        # Local pair không bao giờ được thêm vào L_t.
        self.backtracking.remove_covered_entry(cu)

        # Sau local backtracking coi đây là một run mới.
        self.local_motion.isSweeping = False

        self._remove_local_covered_pairs(
            local_pairs
        )

        self._record_local_pairs(
            local_pairs,
            hole_cells
        )

        return True

    # ============================================================
    # §4.4.4 - Đường trở về q_resume
    # ============================================================

    def _covered_bfs(
        self,
        start: tuple,
        goal: tuple
    ):
        # """
        # Paper chỉ yêu cầu:
        # "lập một đường qua các ô đã được bao phủ".

        # Paper không chỉ định thuật toán cụ thể ở bước này.
        # Ở đây dùng BFS 4-neighbor để tìm một đường qua C_covered.
        # """

        if start not in self.robot.covered:
            return None

        if goal not in self.robot.covered:
            return None

        queue = deque([start])
        parent = {
            start: None
        }

        while queue:
            current = queue.popleft()

            if current == goal:
                break

            x, y = current

            for nxt in (
                (x + 1, y),
                (x - 1, y),
                (x, y + 1),
                (x, y - 1)
            ):
                if (
                nxt in self.robot.covered
                and nxt not in parent
                ):
                    parent[nxt] = current
                    queue.append(nxt)

        if goal not in parent:
            return None

        path = []
        current = goal

        while current is not None:
            path.append(current)
            current = parent[current]

        path.reverse()

        return path

    def _qresume_has_work(
        self,
        qresume: dict
    ) -> bool:
        """
        §4.4.4:
        q_resume exhausted nếu cả F/L/R đều không phải
        free-uncovered.
        """

        position = qresume["position"]
        heading = qresume["heading"]

        for direction in ['F', 'L', 'R']:

            # Cell lúc q_resume không phải free
            if qresume["observed"][direction] != "free":
                continue

            cell = self._relative_neighbor(
                position,
                heading,
                direction
            )

            # Free nhưng đã covered -> không còn nhánh mới.
            if cell not in self.robot.covered:
                return True

        return False

    def _resume_from_qresume(
        self,
        qresume: dict
    ):
        """
        §4.4.4:
        đi qua các ô đã covered để trở lại q_resume,
        sau đó khôi phục heading.
        """

        current = (
            self.robot.x,
            self.robot.y
        )

        target = qresume["position"]

        path = self._covered_bfs(
            current,
            target
        )

        if path is None:
            raise RuntimeError(
                "Cannot return to q_resume through C_covered."
            )

        for cell in path[1:]:
            self.robot.move(*cell)

        # Khôi phục đúng heading đã lưu.
        self.robot.dir = qresume["heading"]

        return path

    # ============================================================
    # §4.4.4 - MAIN HOLE COVERAGE
    # ============================================================

    def cover_hole(
        self,
        hole: dict
    ) -> dict:
        """
        Toàn bộ cơ chế §4.4.4.
        """

        hole_cells = set(
            hole["cells"]
        )

        # --------------------------------------------------------
        # 1. Xác định c_entry_s và q_resume.
        # --------------------------------------------------------

        entry, qresume = self._prepare_entry(
            hole
        )

        # --------------------------------------------------------
        # 2. Từ q_resume đi một bước vào c_entry_s.
        # --------------------------------------------------------

        self._move_one_step_to(entry)

        # c_entry_s vừa được bao phủ.
        self.backtracking.remove_covered_entry(
            entry
        )

        # --------------------------------------------------------
        # 3. Tạo danh sách local backtracking pair.
        #
        # KHÔNG thêm vào L_t global.
        # --------------------------------------------------------

        local_pairs = []

        self._record_local_pairs(
            local_pairs,
            hole_cells
        )

        # --------------------------------------------------------
        # 4. Bao phủ H bằng Adaptive Motion.
        # --------------------------------------------------------

        while True:

            uncovered = {
                cell
                for cell in hole_cells
                if cell not in self.robot.covered
            }

            # H đã hoàn tất.
            if not uncovered:
                break

            # Chỉ xét F/L/R trong H.
            feasible = (
                self.local_motion
                .find_feasible_direction_in_region(
                    hole_cells
                )
            )

            action = self.local_motion.dirDecide(
                feasible
            )

            if action is not None:

                # Bao phủ trực tiếp một bước.
                new_cell = (
                    self.local_motion
                    .straight_run_in_region(
                        action,
                        hole_cells
                    )
                )

                # Pair global nào có c_u = new_cell
                # thì phải được loại.
                self.backtracking.remove_covered_entry(
                    new_cell
                )

                self._remove_local_covered_pairs(
                    local_pairs
                )

                self._record_local_pairs(
                    local_pairs,
                    hole_cells
                )

                continue

            # ----------------------------------------------------
            # 5. Không còn hướng trực tiếp nhưng H vẫn còn ô
            #    chưa được phủ -> local backtracking.
            # ----------------------------------------------------

            if not self._local_backtrack(
                local_pairs,
                hole_cells
            ):
                raise RuntimeError(
                    "H still contains uncovered cells "
                    "but no local backtracking pair exists."
                )

        # --------------------------------------------------------
        # 6. H hoàn tất:
        #    local pairs và local map tạm thời bị loại.
        # --------------------------------------------------------

        local_pairs.clear()

        # --------------------------------------------------------
        # 7. Kiểm tra q_resume exhausted.
        # --------------------------------------------------------

        if not self._qresume_has_work(
            qresume
        ):
            return {
                "completed": True,
                "returned_to_qresume": False,
                "qresume_exhausted": True,
                "need_global_backtracking":
                    bool(self.backtracking.Lt),
                "qresume": qresume
            }

        # --------------------------------------------------------
        # 8. q_resume vẫn còn nhánh chưa phủ:
        #    quay trở lại q_resume qua C_covered.
        # --------------------------------------------------------

        return_path = (
            self._resume_from_qresume(
                qresume
            )
        )

        return {
            "completed": True,
            "returned_to_qresume": True,
            "qresume_exhausted": False,
            "need_global_backtracking": False,
            "qresume": qresume,
            "return_path": return_path
        }