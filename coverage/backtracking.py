from collections import deque

from planning.theta_star import ThetaStar


class Backtracking:
    """
    Quản lý:

        1. Global backtracking pairs L_t
        2. Local backtracking pairs bên trong hole H

    Global:
        §4.5.1 + §4.5.2

    Local:
        §4.4.4
    """

    def __init__(
        self,
        map,
        robot,
        sensor
    ):
        self.map = map
        self.robot = robot
        self.sensor = sensor

        # L_t
        self.Lt = []

        self.theta_star = ThetaStar(
            map
        )

    # ============================================================
    # Relative directions
    # ============================================================

    def direction_vector(
        self,
        direction: str
    ):
        dx, dy = self.robot.dir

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

    def add_vector(
        self,
        pos,
        vector
    ):
        return (
            pos[0] + vector[0],
            pos[1] + vector[1]
        )

    def neighbor(
        self,
        pos,
        direction
    ):
        return self.add_vector(
            pos,
            self.direction_vector(
                direction
            )
        )

    # ============================================================
    # Trạng thái ô
    # ============================================================

    def _is_free_uncovered(
        self,
        pos
    ) -> bool:

        x, y = pos

        if not self.map.inMap(x, y):
            return False

        if pos in self.robot.covered:
            return False

        return (
            self.sensor.get_state(
                self.robot,
                x,
                y,
                metric="OFS",
                map=self.map
            )
            == "free"
        )

    def _is_blocked(
        self,
        pos
    ) -> bool:

        x, y = pos

        if not self.map.inMap(x, y):
            return True

        # Eq. (20):
        # free-covered được xem như blocking.
        if pos in self.robot.covered:
            return True

        return (
            self.sensor.get_state(
                self.robot,
                x,
                y,
                metric="OFS",
                map=self.map
            )
            == "blocked"
        )

    def _is_uncovered_in_region(
        self,
        pos,
        region
    ) -> bool:

        return (
            pos in region
            and pos not in self.robot.covered
        )

    # ============================================================
    # §4.5.1 - Eq. (29): χ_t
    # ============================================================

    def _chi(
        self,
        cu,
        cx
    ) -> bool:

        """
        χ_t(c_u, c_x) = 1 khi:

            c_u = free-uncovered
            c_x = blocked hoặc free-covered
        """

        return (
            self._is_free_uncovered(cu)
            and
            self._is_blocked(cx)
        )

    # ============================================================
    # §4.5.1 - Eq. (30)
    #
    # Sáu local configurations:
    #
    # LEFT:
    #   (a) χ(c_L1, c_LF1)
    #   (b) χ(c_L1, c_LB1)
    #   (c) χ(c_L1, c_F1)
    #
    # RIGHT:
    #   (d) χ(c_R1, c_RF1)
    #   (e) χ(c_R1, c_RB1)
    #   (f) χ(c_R1, c_F1)
    # ============================================================

    def detect_pairs_at(
        self,
        cell=None,
        region=None
    ):
        """
        region = None:
            phát hiện global backtracking pair.

        region = H:
            phát hiện local pair trong hole.
        """

        if cell is None:
            cell = (
                self.robot.x,
                self.robot.y
            )

        if cell not in self.robot.covered:
            return []

        if (
            region is not None
            and cell not in region
        ):
            return []

        c = cell

        cF = self.neighbor(c, 'F')
        cL = self.neighbor(c, 'L')
        cR = self.neighbor(c, 'R')

        cLF = self.neighbor(cL, 'F')
        cLB = self.neighbor(cL, 'B')

        cRF = self.neighbor(cR, 'F')
        cRB = self.neighbor(cR, 'B')

        pairs = []

        # --------------------------------------------------------
        # LEFT pair: (c, c_L1)
        # --------------------------------------------------------

        left_target = (
            self._is_free_uncovered(cL)
        )

        left_case_a = (
            self._chi(cL, cLF)
        )

        left_case_b = (
            self._chi(cL, cLB)
        )

        left_case_c = (
            self._chi(cL, cF)
        )

        # §4.4.4:
        # local configurations (c) dùng điều kiện:
        # c_F1 KHÔNG còn là free-uncovered thuộc H.
        if region is not None and left_target:

            left_case_c = (
                not self._is_uncovered_in_region(
                    cF,
                    region
                )
            )

            left_case_c = (
                self._is_uncovered_in_region(
                    cL,
                    region
                )
                and left_case_c
            )

        if (
            left_case_a
            or left_case_b
            or left_case_c
        ):
            if (
                region is None
                or cL in region
            ):
                pairs.append(
                    (c, cL)
                )

        # --------------------------------------------------------
        # RIGHT pair: (c, c_R1)
        # --------------------------------------------------------

        right_target = (
            self._is_free_uncovered(cR)
        )

        right_case_d = (
            self._chi(cR, cRF)
        )

        right_case_e = (
            self._chi(cR, cRB)
        )

        right_case_f = (
            self._chi(cR, cF)
        )

        if region is not None and right_target:

            right_case_f = (
                not self._is_uncovered_in_region(
                    cF,
                    region
                )
            )

            right_case_f = (
                self._is_uncovered_in_region(
                    cR,
                    region
                )
                and right_case_f
            )

        if (
            right_case_d
            or right_case_e
            or right_case_f
        ):
            if (
                region is None
                or cR in region
            ):
                pairs.append(
                    (c, cR)
                )

        return pairs

    # ============================================================
    # Algorithm 1 - xử lý riêng ô B tại c0
    # ============================================================

    def initialize_start_pair(
        self,
        has_feasible_direction: bool
    ):
        """
        Algorithm 1, lines 8-14.
        """

        if not has_feasible_direction:
            return

        c0 = (
            self.robot.x,
            self.robot.y
        )

        cB = self.neighbor(
            c0,
            'B'
        )

        if self._is_free_uncovered(cB):
            self._append_pair(
                (c0, cB)
            )

    # ============================================================
    # Duy trì L_t
    # ============================================================

    def _append_pair(
        self,
        pair
    ):
        if pair not in self.Lt:
            self.Lt.append(pair)

    def remove_covered_entry(
        self,
        cell
    ):
        """
        Eq. (33):
        R_t = các pair có c_u = c_t
        """

        self.Lt = [
            (cb, cu)
            for cb, cu in self.Lt
            if cu != cell
        ]

    def update_after_cover(
        self,
        cell=None
    ):
        """
        Eq. (34):

            L_t = (L_{t-1} - R_t) union B_t

        Dùng cho MAIN coverage.

        Lưu ý:
        trong hole H KHÔNG gọi method này,
        vì local pair không được phép đi vào L_t.
        """

        if cell is None:
            cell = (
                self.robot.x,
                self.robot.y
            )

        # R_t
        self.remove_covered_entry(
            cell
        )

        # B_t
        new_pairs = (
            self.detect_pairs_at(
                cell
            )
        )

        for pair in new_pairs:
            self._append_pair(
                pair
            )

    # ============================================================
    # Local backtracking trong H
    # ============================================================

    def covered_path_bfs(
        self,
        start,
        goal,
        allowed
    ):
        """
        Đường đi ngắn nhất 4-neighbor
        chỉ qua những ô đã covered.
        """

        if start not in allowed:
            return None

        if goal not in allowed:
            return None

        queue = deque([
            start
        ])

        parent = {
            start: None
        }

        while queue:

            current = queue.popleft()

            if current == goal:
                return self._reconstruct_bfs_path(
                    parent,
                    goal
                )

            x, y = current

            for nxt in (
                (x + 1, y),
                (x - 1, y),
                (x, y + 1),
                (x, y - 1)
            ):

                if (
                    nxt in allowed
                    and nxt not in parent
                ):
                    parent[nxt] = current
                    queue.append(nxt)

        return None

    def select_local_pair(
        self,
        local_pairs,
        hole_cells
    ):
        """
        §4.4.4 không quy định thứ tự chọn giữa các local pairs.

        Implementation choice:
        chọn backtracking point gần nhất theo BFS
        trên các ô đã covered thuộc H.
        """

        current = (
            self.robot.x,
            self.robot.y
        )

        allowed = (
            self.robot.covered
            .intersection(hole_cells)
        )

        best_pair = None
        best_path = None
        best_distance = None

        for pair in local_pairs:

            cb, cu = pair

            if cu in self.robot.covered:
                continue

            path = self.covered_path_bfs(
                current,
                cb,
                allowed
            )

            if path is None:
                continue

            distance = len(path) - 1

            if (
                best_distance is None
                or
                distance < best_distance
            ):
                best_pair = pair
                best_path = path
                best_distance = distance

        if best_pair is None:
            return None

        return {
            "pair": best_pair,
            "path": best_path
        }

    # ============================================================
    # §4.5.2 - GLOBAL BACKTRACK
    # ============================================================

    def backtrack(self):
        """
        Khi A_t = ∅ và L_t != ∅:

            1. Multi-goal Theta*
            2. Đi trên C_covered tới c_b
            3. Đi vào c_u
            4. Tiếp tục coverage
        """

        if not self.Lt:
            return None

        start = (
            self.robot.x,
            self.robot.y
        )

        result = (
            self.theta_star
            .multi_goal_path(
                start,
                self.Lt,
                self.robot.covered
            )
        )

        if result is None:
            raise RuntimeError(
                "No Theta* path exists to a backtracking point."
            )

        path = result["path"]

        cb, cu = result["pair"]

        # --------------------------------------------------------
        # Eq. (38) + Eq. (42):
        # đi trên C_covered.
        #
        # Vì tất cả cell trong path đều đã covered,
        # C_covered không thay đổi.
        # --------------------------------------------------------

        for cell in path[1:]:
            self.robot.move(*cell)

        # --------------------------------------------------------
        # c_u là N4(c_b), nên hướng từ c_b -> c_u
        # là một hướng của grid.
        # --------------------------------------------------------

        heading = self._direction_between(
            cb,
            cu
        )

        self._set_heading_to(
            heading
        )

        # Đi vào nhánh chưa được bao phủ.
        self.robot.move(*cu)

        # c_u vừa được cover:
        # remove pair c_u và cập nhật pair mới tại c_u.
        self.update_after_cover(
            cu
        )

        return {
            "path": path,
            "backtracking_point": cb,
            "entry_cell": cu
        }

    # ============================================================
    # Heading utilities
    # ============================================================

    def _direction_between(
        self,
        a,
        b
    ):
        dx = b[0] - a[0]
        dy = b[1] - a[1]

        if (dx, dy) not in {
            (1, 0),
            (-1, 0),
            (0, 1),
            (0, -1)
        }:
            raise ValueError(
                "c_u must be N4-neighbor of c_b."
            )

        return (
            dx,
            dy
        )

    def _set_heading_to(
        self,
        target_dir
    ):
        target_dir = tuple(
            target_dir
        )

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
            "Target heading must be cardinal."
        )

    def _reconstruct_bfs_path(
        self,
        parent,
        goal
    ):
        path = []

        current = goal

        while current is not None:

            path.append(current)

            current = parent[current]

        path.reverse()

        return path