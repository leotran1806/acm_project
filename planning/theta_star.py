import heapq
import math
from itertools import count


class ThetaStar:
    """
    §4.5.2 - Multi-goal Theta* cho global backtracking.

    Search chỉ được phép trên C_covered.
    Goal là backtracking point c_b của một pair trong L_t.
    """

    NEIGHBOR_8 = (
        (-1, -1), (0, -1), (1, -1),
        (-1,  0),           (1,  0),
        (-1,  1), (0,  1), (1, 1)
    )

    def __init__(self, map):
        self.map = map

    # ============================================================
    # Utility
    # ============================================================

    def _distance(
        self,
        a: tuple[int, int],
        b: tuple[int, int]
    ) -> float:
        return math.hypot(
            b[0] - a[0],
            b[1] - a[1]
        )

    def _neighbors(
        self,
        cell: tuple[int, int],
        covered: set[tuple[int, int]]
    ):
        x, y = cell

        for dx, dy in self.NEIGHBOR_8:
            nxt = (x + dx, y + dy)

            if (
                self.map.inMap(*nxt)
                and nxt in covered
            ):
                yield nxt

    # ============================================================
    # §4.5.2 - Line of Sight
    # ============================================================

    def _supercover_cells(
        self,
        start: tuple[int, int],
        goal: tuple[int, int]
    ):
        """
        Trả về tất cả các ô mà đoạn nối tâm start -> goal chạm vào.

        Khi đường đi đi đúng qua góc của các ô:
        cả hai ô bên cạnh góc đều được đưa vào.

        Vì vậy Theta* không được phép "cắt góc".
        """

        x1, y1 = start
        x2, y2 = goal

        dx = abs(x2 - x1)
        dy = abs(y2 - y1)

        sx = 1 if x2 >= x1 else -1
        sy = 1 if y2 >= y1 else -1

        x = x1
        y = y1

        ix = 0
        iy = 0

        cells = [
            (x, y)
        ]

        while ix < dx or iy < dy:

            lhs = (
                (1 + 2 * ix) * dy
            )

            rhs = (
                (1 + 2 * iy) * dx
            )

            if lhs == rhs:

                # Đường đi qua đúng một corner.
                side_x = (
                    x + sx,
                    y
                )

                side_y = (
                    x,
                    y + sy
                )

                if side_x not in cells:
                    cells.append(side_x)

                if side_y not in cells:
                    cells.append(side_y)

                x += sx
                y += sy

                ix += 1
                iy += 1

                if (x, y) not in cells:
                    cells.append((x, y))

            elif lhs < rhs:

                x += sx
                ix += 1

                cells.append((x, y))

            else:

                y += sy
                iy += 1

                cells.append((x, y))

        return cells

    def line_of_sight(
        self,
        start: tuple[int, int],
        goal: tuple[int, int],
        covered: set[tuple[int, int]]
    ) -> bool:
        """
        §4.5.2:

        Một link Theta* chỉ hợp lệ khi toàn bộ đoạn thẳng
        nằm trong C_covered.
        """

        if start not in covered:
            return False

        if goal not in covered:
            return False

        cells = self._supercover_cells(
            start,
            goal
        )

        return all(
            cell in covered
            for cell in cells
        )

    # ============================================================
    # §4.5.2 - Multi-goal Theta*
    # ============================================================

    def multi_goal_path(
        self,
        start: tuple[int, int],
        pairs: list[
            tuple[
                tuple[int, int],
                tuple[int, int]
            ]
        ],
        covered: set[tuple[int, int]]
    ):
        """
        Eq. (36):

            h_t(c)
            = min ||p(c) - p(c_b)||_2

        với mọi (c_b, c_u) thuộc L_t.

        Search kết thúc khi gặp một c_b.
        """

        if start not in covered:
            return None

        if not pairs:
            return None

        # --------------------------------------------------------
        # Giữ nguyên thứ tự L_t.
        #
        # Nếu nhiều pair có cùng c_b thì paper chọn c_u
        # của pair xuất hiện đầu tiên trong L_t.
        # --------------------------------------------------------

        unique_goals = []
        goal_to_pair = {}

        for cb, cu in pairs:

            if cb not in goal_to_pair:
                goal_to_pair[cb] = (
                    cb,
                    cu
                )

                unique_goals.append(cb)

        goals = set(unique_goals)

        if start in goals:

            pair = goal_to_pair[start]

            return {
                "path": [start],
                "goal": start,
                "pair": pair
            }

        # --------------------------------------------------------
        # Eq. (36): multi-goal heuristic.
        # --------------------------------------------------------

        def heuristic(cell):
            return min(
                self._distance(
                    cell,
                    goal
                )
                for goal in unique_goals
            )

        g_score = {
            start: 0.0
        }

        parent = {
            start: start
        }

        open_heap = []
        counter = count()

        heapq.heappush(
            open_heap,
            (
                heuristic(start),
                next(counter),
                start
            )
        )

        closed = set()

        while open_heap:

            _, _, current = (
                heapq.heappop(
                    open_heap
                )
            )

            if current in closed:
                continue

            # ----------------------------------------------------
            # Đã tới c_b.
            # ----------------------------------------------------

            if current in goals:

                path = (
                    self._reconstruct_path(
                        parent,
                        start,
                        current
                    )
                )

                return {
                    "path": path,
                    "goal": current,
                    "pair": goal_to_pair[current]
                }

            closed.add(current)

            # ----------------------------------------------------
            # Theta* relaxation
            # ----------------------------------------------------

            for neighbor in self._neighbors(
                current,
                covered
            ):

                if neighbor in closed:
                    continue

                parent_current = parent[current]

                # Thử nối trực tiếp neighbor với parent(current).
                if self.line_of_sight(
                    parent_current,
                    neighbor,
                    covered
                ):

                    candidate_parent = (
                        parent_current
                    )

                    tentative_g = (
                        g_score[parent_current]
                        +
                        self._distance(
                            parent_current,
                            neighbor
                        )
                    )

                else:

                    candidate_parent = current

                    tentative_g = (
                        g_score[current]
                        +
                        self._distance(
                            current,
                            neighbor
                        )
                    )

                # Relaxation
                if tentative_g < g_score.get(
                    neighbor,
                    math.inf
                ):

                    g_score[neighbor] = (
                        tentative_g
                    )

                    parent[neighbor] = (
                        candidate_parent
                    )

                    f_score = (
                        tentative_g
                        +
                        heuristic(neighbor)
                    )

                    heapq.heappush(
                        open_heap,
                        (
                            f_score,
                            next(counter),
                            neighbor
                        )
                    )

        return None

    # ============================================================
    # Reconstruct Theta* path
    # ============================================================

    def _reconstruct_path(
        self,
        parent,
        start,
        goal
    ):
        path = [goal]

        current = goal

        while current != start:

            current = parent[current]

            path.append(current)

        path.reverse()

        return path