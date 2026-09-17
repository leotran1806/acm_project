import math
from collections import deque
class HoleDetector:
    def __init__(self, map ,robot, sensor):
        self.map = map
        self.robot = robot
        self.sensor = sensor
    FREE_COVERED = "free-covered"
    BLOCKED = "blocked"
    FREE_UNCOVERED = "free-uncovered"
    UNKNOWN = "unknown"
    def direction_vector(self, direction: str) -> tuple:
        dx, dy = self.robot.dir
        if direction == 'L':
            return (dy, -dx)
        elif direction == 'R':
            return (-dy, dx)
        elif direction == 'F':
            return (dx, dy)
        elif direction == 'B':
            return (-dx, -dy)
        raise ValueError(f"Unsupported direction: {direction}")

    def add_vector(self, pos: tuple[int, int], vector: tuple[int, int]) -> tuple:
        return (pos[0] + vector[0], pos[1] + vector[1])

    def neighbor(self, pos: tuple[int, int], direction: str) -> tuple:
        vector = self.direction_vector(direction)
        return self.add_vector(pos, vector)

    # Tìm 4 ô lân cận để giải quyết 4 cases
    def N4_find(self, pos: tuple):
        N4_list = []
        return [self.neighbor(pos, d) for d in ['F', 'L', 'R', 'B']]
    
    def get_state(self, pos: tuple) -> str:
        x, y = pos
        if pos in self.robot.covered:
            return self.FREE_COVERED
        if not self.map.inMap(x, y):
            return self.BLOCKED
        observed_state = self.sensor.get_state(self.robot, x, y, metric="OFS", map=self.map)
        if observed_state == "free":
            return self.FREE_UNCOVERED
        elif observed_state == "blocked":
            return self.BLOCKED
        return self.UNKNOWN
    
    def is_free_uncovered(self, pos: tuple) -> bool:
        return self.get_state(pos) == self.FREE_UNCOVERED
    def is_blocked(self, pos: tuple) -> bool:
        return self.get_state(pos) == self.BLOCKED
    
    def localMapBuilding(self) -> set:
        centerX = self.robot.x
        centerY = self.robot.y
        local_map = set()
        rho = self.sensor.sense_range
        for y in range(1, self.map.rows):
            for x in range(1, self.map.cols):
                distance_squared =  (centerX - x) ** 2 + (centerY - y) ** 2
                if distance_squared <= rho ** 2:
                    local_map.add((x, y))
        return local_map
        
    # Phát hiện candidate hole
    def candidateHoleDetecting(self, foward_available: bool, next_action: str | None) -> list:
        candidates = set()
        currentPos = (self.robot.x, self.robot.y)
        if foward_available:
            # Case 1: c^1_L = Free-uncovered, c^1_LB = Blocked trong Chế độ forward
                leftCell_F = self.neighbor(currentPos, 'L')
                leftBackCell_F = self.neighbor(leftCell_F, 'B')
                if self.is_free_uncovered(leftCell_F) and self.is_blocked(leftBackCell_F):
                    candidates.add(leftCell_F)
                        
                # Case 2: c^1_R = Free-uncovered, c^1_RB = Blocked trong Chế độ forward
                rightCell_F = self.neighbor(currentPos, 'R')
                rightBackCell_F = self.neighbor(rightCell_F, 'B')
                if self.is_free_uncovered(rightCell_F) and self.is_blocked(rightBackCell_F):
                    candidates.add(rightCell_F)
        else:
        # Case 3: Không còn forward, next_action = 'R', c^1_F = Blocked, c^1_L = Free-uncovered
            if next_action == 'R':
                leftCell_UF = self.neighbor(currentPos, 'L')
                if self.is_free_uncovered(leftCell_UF):
                    candidates.add(leftCell_UF)
            if next_action == 'L':
                rightCell_UF = self.neighbor(currentPos, 'R')
                if self.is_free_uncovered(rightCell_UF):
                    candidates.add(rightCell_UF)
        
        return list(candidates)
    
    def build_gate(self, candidates: tuple):
        gate = set()
        forward_vector = self.direction_vector('F') # Lấy vector cơ sở theo hướng F của robot
        rho = self.sensor.sense_range
        max_index = math.sqrt(rho ** 2 - 1)
        for i in range(math.floor(max_index) + 1):
            x = candidates[0] + i * forward_vector[0]
            y = candidates[1] + i * forward_vector[1]
            current_cell = (x, y)
            if not self.map.inMap(x, y):
                return None
            state = self.get_state(current_cell)
            if state == self.BLOCKED:
                return {"candidates": candidates, "gate": gate, "blocking_cell": current_cell }
            if state == self.UNKNOWN:
                return None
            gate.add(current_cell)
        return None
    
    def crossGate(self, currentCell: tuple, nextCell: tuple, gate, candidates: tuple) -> bool:
        if not currentCell in gate:
            return False
        direction_vector = (self.robot.x - candidates[0], self.robot.y - candidates[1])
        currentVector = (nextCell[0] - currentCell[0], nextCell[1] - currentCell[1])
        dx1, dy1 = direction_vector
        dx2, dy2 = currentVector
        cross_product = dx1 * dy2 - dy1 * dx2
        dot_product = dx1 * dx2 + dy1 * dy2
        if cross_product == 0 and dot_product > 0:
        # Hai vector CÙNG PHƯƠNG CÙNG HƯỚNG
            return True
        return False
        
    def holeVerify_BFS(self, candidate: tuple, gate: set, local_map: set) -> tuple:
        if candidate not in local_map:
            return set(), False
        if self.get_state(candidate) != self.FREE_UNCOVERED:
            return set(), False
        holeCells = set()
        queue = deque()
        holeCells.add(candidate)
        queue.append(candidate)
        while queue:
            current = queue.popleft()
            x, y = current
            neighbors = [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]
            for nextCell in neighbors:
                if self.crossGate(current, nextCell, gate, candidate):
                    continue
                state = self.get_state(nextCell)
                if state == self.UNKNOWN:
                    return holeCells, False
                if state != self.FREE_UNCOVERED:
                    continue
                if state == self.FREE_UNCOVERED and nextCell not in local_map:
                    print(f'Cell({x}, {y}) not in local Map')
                    return holeCells, False
                if nextCell in holeCells:
                    continue
                holeCells.add(nextCell)
                queue.append(nextCell)
        return (holeCells, True)

    def processCandidates(self, candidate: tuple):
        local_map = self.localMapBuilding()
        gate_info = self.build_gate(candidate)
        if gate_info is None:
            return {"candidate": candidate, "gate": set(), "blocking_cell": None, "is_hole": False}
        gate = gate_info["gate"]
        blockingCell = gate_info["blocking_cell"]
        holeCells, isHole = self.holeVerify_BFS(candidate, gate, local_map)
        return {"candidate": candidate, "gate": gate, "blocking_cell": blockingCell, "cells": holeCells, "is_hole": isHole}
    
    def detect_and_verify_holes(self, forward_available: bool, next_action: str | None) -> list:
        candidates = self.candidateHoleDetecting(forward_available, next_action)
        verified_holes = []
        for candidate in candidates:
            result = self.processCandidates(candidate)
            if result["is_hole"]:
                verified_holes.append(result)
        
        return verified_holes
    
    def chooseHoles(self, holes: list):
        if not holes:
            return None
        holes_sorted = sorted(holes, key= lambda hole: len(hole["cells"]))
        return holes_sorted[0]