# robot ACM (LOS / OFS) của MỘT robot, chạy trong hệ đa robot (tầng robot, Phát)
# tách từ ACM_LOS_FINAL.py, logic chọn hướng / hole / cặp quay lui / Theta* GIỮ NGUYÊN
# tuân thủ HỢP ĐỒNG protocol.py (10 quy tắc, mục 3.5 đặc tả) + README mục 4:
#   - run() là generator: yield Intent, nhận Response (1 lần send = 1 bước thời gian)
#   - self.covered TRỎ CHUNG shared.covered: KHÔNG bao giờ gán lại, KHÔNG tự .add()  (M2)(M3)
#   - cặp quay lui: chỉ ghi qua shared.addPairs(); KHÔNG sửa shared.L; điều phối tự xóa cặp (M9)
#   - đặt chỗ đích, tabu, bất biến, chống kẹt: do điều phối lo (conflict.py, deadlock.py)
#   - đoạn Theta* tách thành dãy ô bằng splitSegmentToCells (grid_utils); self.path vẫn chỉ ghi
#     các ĐỈNH của đường Theta* như ACM gốc -> L(P), NT(P) không đổi; self.trace ghi từng ô thật sự đi qua
# bỏ so với bản cũ (đã có chỗ khác lo): temp_avoid / loser_policy, reserve_hole / res_hole,
#   thang deadlock trong robot (_dodge, avoidRobots, dodge), turn_cost_steps, maxRunSteps, SYNC
# note:
# self.pos: ô đang đứng (cập nhật khi Response.ok hoặc forceStep)
# self.heading: 'N'/'E'/'S'/'W', luôn là 1 hướng trục
# self.path: list cấu hình (dòng, cột, góc) giống ACM_LOS_FINAL.py -> metrics.py, viz.py dùng
# self.lastResp / self.abortFlag: Response cuối của stepTo / có nhận ABORT ở bước vừa rồi

import math
import heapq
from collections import deque

from ..protocol import Kind, Mode, Reason, Intent, makeStayIntent, getStepAngle
from ..grid_utils import splitSegmentToCells

DANH_SACH_HUONG = ['N', 'E', 'S', 'W']
# dựa trên bản đồ thực tế
BUOC_DI = {
    'N': (-1, 0),
    'E': (0, 1),
    'S': (1, 0),
    'W': (0, -1),
}
# chọn hướng Đông làm 0 độ, tự quy ước
GOC_CUA_HUONG = {}
for _h in DANH_SACH_HUONG:
    GOC_CUA_HUONG[_h] = math.atan2(BUOC_DI[_h][0], BUOC_DI[_h][1])


# thật sự xoay robot theo kieuQuay
def turnRobot(huong_hien_tai, kieuQuay):
    viTri = DANH_SACH_HUONG.index(huong_hien_tai)
    if kieuQuay == 'L':
        return DANH_SACH_HUONG[(viTri - 1) % 4]
    elif kieuQuay == 'R':
        return DANH_SACH_HUONG[(viTri + 1) % 4]
    elif kieuQuay == 'B':
        return DANH_SACH_HUONG[(viTri + 2) % 4]
    return huong_hien_tai


# giống y chang turnRobot nhưng chỉ nhìn hướng quay mà ko quay thật
def getAbsoluteDirection(huong_hien_tai, huongTuongDoi):
    if huongTuongDoi == 'F':
        return huong_hien_tai
    return turnRobot(huong_hien_tai, huongTuongDoi)


# o: vị trí hiện tại, buoc: hướng sắp bước theo, k = 1 mặc định bước 1 bước
def moveCell(o, buoc, k = 1):
    return (o[0] + buoc[0] * k, o[1] + buoc[1] * k)


def getNeighbors4(o):
    dong, cot = o
    return [(dong - 1, cot), (dong + 1, cot), (dong, cot - 1), (dong, cot + 1)]


def normalizeAngle(goc):
    goc = (goc + math.pi) % (2 * math.pi) - math.pi
    if goc <= - math.pi:
        goc = goc + 2 * math.pi
    return goc


def getFreeCells(grid):
    ketQua = set()
    for dong in range(len(grid)):
        for cot in range(len(grid[0])):
            if grid[dong][cot] == 0:
                ketQua.add((dong, cot))
    return ketQua


class ACMRobot:
    # robotId: ID; grid: bản đồ thật (CHỈ để giả lập cảm biến); shared: SharedState
    # sensing: 'LOS' (có che khuất) hoặc 'OFS' (ko che khuất)
    def __init__(self, robotId, grid, shared, rho = 3.0, huongBanDau = 'N', sensing = 'LOS'):
        if rho < math.sqrt(2):
            raise ValueError("rho qua nho")
        if sensing not in ('LOS', 'OFS'):
            raise ValueError("sensing phai la 'LOS' hoac 'OFS'")
        if huongBanDau not in BUOC_DI:
            raise ValueError("huongBanDau phai la N, E, S hoac W")
        start = shared.positions[robotId]
        if not (0 <= start[0] < len(grid) and 0 <= start[1] < len(grid[0])):
            raise ValueError("nam ngoai ban do")
        if grid[start[0]][start[1]] == 1:
            raise ValueError("o bat dau la vat can")

        self.robotId = robotId
        self.id = robotId
        self.grid = grid
        self.soDong = len(grid)
        self.soCot = len(grid[0])
        self.rho = rho
        self.sensing = sensing
        self.shared = shared

        self.pos = start
        self.heading = huongBanDau
        self.mode = Mode.COVER

        # ---- DÙNG CHUNG (M2)(M3): KHÔNG gán lại, KHÔNG tự add ----
        self.covered = shared.covered

        self.path = [(start[0], start[1], GOC_CUA_HUONG[huongBanDau])]   # P (10), chỉ các đỉnh
        self.trace = [start]                                              # ô thật sự đi qua theo từng bước
        self.moves = []                                                   # (src, dst, loại) để vẽ

        self.soLanQuayLuiToanCuc = 0
        self.soHoleDaBaoPhu = 0
        self.soLanResumeCan = 0
        self.soLanQuayLuiCucBo = 0
        self.soLanDungDieuKien26 = 0
        self.demVongLap = 0

        # đa robot
        self.lastResp = None
        self.abortFlag = False
        self.totalWait = 0                   # số lần bị từ chối
        self.cancelledBacktracks = 0
        self.unreachable = 0
        self._unreachSig = None

    # =====================================================================
    # Cảm biến, điều kiện ô (19)(20) — giữ nguyên ACM_LOS_FINAL, đọc covered CHUNG
    # =====================================================================
    def isInsideMap(self, o):
        return 0 <= o[0] < self.soDong and 0 <= o[1] < self.soCot

    def getCellsOnLine(self, A, B):
        dong0, cot0 = A
        dong1, cot1 = B
        dDong = dong1 - dong0
        dCot = cot1 - cot0
        danhsachT = {0.0, 1.0}
        if dDong != 0:
            for k in range(min(dong0, dong1), max(dong0, dong1) + 1):
                for j in (k - 0.5, k + 0.5):
                    temp = (j - dong0) / dDong
                    if 0.0 < temp < 1.0:
                        danhsachT.add(temp)
        if dCot != 0:
            for k in range(min(cot0, cot1), max(cot0, cot1) + 1):
                for j in (k - 0.5, k + 0.5):
                    temp = (j - cot0) / dCot
                    if 0.0 < temp < 1.0:
                        danhsachT.add(temp)
        danhsachT = sorted(danhsachT)
        ketQua = []
        for i in range(len(danhsachT) - 1):
            t = (danhsachT[i] + danhsachT[i + 1]) / 2.0
            o = (round(dong0 + dDong * t), round(cot0 + dCot * t))
            if o != A and o != B and o not in ketQua:
                ketQua.append(o)
        return ketQua

    def isSightBlocked(self, A, B):
        for o in self.getCellsOnLine(A, B):
            if not self.isInsideMap(o) or self.grid[o[0]][o[1]]:
                return True
        return False

    def senseCell(self, o, diemDung = None):
        if diemDung is None:
            diemDung = self.pos
        if not self.isInsideMap(o):
            return 'blocked'
        euclidean_distance = math.hypot(o[0] - diemDung[0], o[1] - diemDung[1])
        if euclidean_distance > math.floor(self.rho):
            return 'unknown'
        if self.sensing == 'LOS' and self.isSightBlocked(o, diemDung):
            return 'unknown'
        if self.grid[o[0]][o[1]] == 1:
            return 'blocked'
        return 'free'

    # (19): vị trí robot khác KHÔNG tính (M3), va chạm do điều phối lo
    def isFreeUncovered(self, o, diemDung = None):
        if self.senseCell(o, diemDung) != 'free':
            return False
        if o in self.covered:                 # covered = C_cov CHUNG
            return False
        return True

    # (20)
    def isBlocked(self, o, diemDung = None):
        if self.senseCell(o, diemDung) == 'blocked':
            return True
        if o in self.covered:
            return True
        return False

    def getCellAt(self, huongTuongDoi, i = 1, viTri = None, huong = None):
        if viTri is None:
            viTri = self.pos
        if huong is None:
            huong = self.heading
        huongThat = getAbsoluteDirection(huong, huongTuongDoi)
        return moveCell(viTri, BUOC_DI[huongThat], i)

    # (13)
    def measureDirection(self, huongTuongDoi, viTri = None, huong = None):
        count = 0
        tamNhin = int(math.floor(self.rho))
        for i in range(1, tamNhin + 1):
            o = self.getCellAt(huongTuongDoi, i, viTri, huong)
            if self.isFreeUncovered(o, viTri):
                count = i
            else:
                break
        return count

    # (14)
    def getFeasibleDirections(self, viTri = None, huong = None):
        doDai = {}
        for huongTuongDoi in ('F', 'L', 'R'):
            doDai[huongTuongDoi] = self.measureDirection(huongTuongDoi, viTri, huong)
        danhSachHuong = [h for h in ('F', 'L', 'R') if doDai[h] > 0]
        return doDai, danhSachHuong

    # (15)(16): danhSachHuong đã theo thứ tự F, L, R nên hòa thì lấy hướng đứng trước
    @staticmethod
    def chooseDirection(doDai, danhSachHuong):
        huongTotNhat = danhSachHuong[0]
        for huongTuongDoi in danhSachHuong:
            if doDai[huongTuongDoi] > doDai[huongTotNhat]:
                huongTotNhat = huongTuongDoi
        return huongTotNhat

    def selectDirection(self, doDai, danhSachHuong):
        return self.chooseDirection(doDai, danhSachHuong)

    # các ô chưa phủ liên tiếp phía trước (tối đa floor(rho)), ô đầu = ô sắp bước vào -> Intent.path
    def aheadCells(self):
        ketQua = []
        for i in range(1, int(math.floor(self.rho)) + 1):
            o = self.getCellAt('F', i)
            if self.isFreeUncovered(o):
                ketQua.append(o)
            else:
                break
        return tuple(ketQua)

    # thêm cấu hình quay tại chỗ vào path nếu góc đổi (tính NT(P))
    def turnToAngle(self, goc):
        gocHienTai = self.path[-1][2]
        if abs(normalizeAngle(goc - gocHienTai)) > 1e-9:
            self.path.append((self.pos[0], self.pos[1], goc))

    def turnTo(self, huong):
        self.heading = huong
        self.turnToAngle(GOC_CUA_HUONG[huong])

    # =====================================================================
    # Cặp quay lui (29)–(35)
    # =====================================================================
    def checkBacktrackCondition(self, oTrong, oChan):
        if self.isFreeUncovered(oTrong) and self.isBlocked(oChan):
            return 1
        return 0

    # trả về list cặp mới (chưa ghi vào đâu cả)
    def computeBacktrackPairs(self):
        oTrai = self.getCellAt('L')
        oPhai = self.getCellAt('R')
        oTruoc = self.getCellAt('F')
        buocTien = BUOC_DI[self.heading]
        oTraiTruoc = moveCell(oTrai, buocTien)
        oTraiSau = moveCell(oTrai, buocTien, -1)
        oPhaiTruoc = moveCell(oPhai, buocTien)
        oPhaiSau = moveCell(oPhai, buocTien, -1)

        capMoi = []
        traiHopLe = (self.checkBacktrackCondition(oTrai, oTraiTruoc) == 1
                     or self.checkBacktrackCondition(oTrai, oTraiSau) == 1
                     or self.checkBacktrackCondition(oTrai, oTruoc) == 1)
        if traiHopLe:
            capMoi.append((self.pos, oTrai))
        phaiHopLe = (self.checkBacktrackCondition(oPhai, oPhaiTruoc) == 1
                     or self.checkBacktrackCondition(oPhai, oPhaiSau) == 1
                     or self.checkBacktrackCondition(oPhai, oTruoc) == 1)
        if phaiHopLe:
            capMoi.append((self.pos, oPhai))
        return capMoi

    # quy tắc 7: gọi SAU khi bước được chấp nhận. addPairs tự bỏ cặp đã có
    def findBacktrackPairs(self):
        capMoi = self.computeBacktrackPairs()
        if len(capMoi) > 0:
            self.shared.addPairs(self.robotId, capMoi)

    # =====================================================================
    # Hole (19)–(28)
    # =====================================================================
    def findHoleCandidates(self, boiCanh, huongSeQuay = None):
        oTrai = self.getCellAt('L')
        oPhai = self.getCellAt('R')
        oTruoc = self.getCellAt('F')
        buocTien = BUOC_DI[self.heading]
        oTraiSau = moveCell(oTrai, buocTien, -1)
        oPhaiSau = moveCell(oPhai, buocTien, -1)
        ketQua = []
        if boiCanh == 'forward':
            if self.isFreeUncovered(oTrai) and self.isBlocked(oTraiSau):
                ketQua.append(('L', oTrai))
            if self.isFreeUncovered(oPhai) and self.isBlocked(oPhaiSau):
                ketQua.append(('R', oPhai))
        else:
            if huongSeQuay == 'R':
                if self.isFreeUncovered(oTrai) and self.isBlocked(oTruoc):
                    ketQua.append(('L', oTrai))
            elif huongSeQuay == 'L':
                if self.isFreeUncovered(oPhai) and self.isBlocked(oTruoc):
                    ketQua.append(('R', oPhai))
        return ketQua

    def buildGate(self, oUngVien):
        buocTien = BUOC_DI[self.heading]
        i = 1
        while i * i + 1 <= self.rho * self.rho:
            if self.isBlocked(moveCell(oUngVien, buocTien, i)):
                return i, [moveCell(oUngVien, buocTien, j) for j in range(i)]
            i = i + 1
        return None

    def buildLocalMap(self):
        dongRobot, cotRobot = self.pos
        banKinh = int(math.floor(self.rho))
        banDoNho = set()
        for dong in range(dongRobot - banKinh, dongRobot + banKinh + 1):
            for cot in range(cotRobot - banKinh, cotRobot + banKinh + 1):
                distance = (dong - dongRobot) ** 2 + (cot - cotRobot) ** 2
                if distance <= self.rho ** 2 and self.isInsideMap((dong, cot)):
                    banDoNho.add((dong, cot))
        return banDoNho

    # (25)
    def getCellState(self, o):
        if o in self.covered:
            return 'free-covered'
        trangThai = self.senseCell(o)
        if trangThai == 'blocked':
            return 'blocked'
        if trangThai == 'free':
            return 'free-uncovered'
        return 'unknown'

    # Thuật toán 2
    def verifyHoleBFS(self, oUngVien, danhSachOCuaCong, banDoNho):
        huongRaNgoai = (self.pos[0] - oUngVien[0], self.pos[1] - oUngVien[1])
        tapCong = set(danhSachOCuaCong)

        def laCanhBiCam(o1, o2):
            if o1 in tapCong and o2 == moveCell(o1, huongRaNgoai):
                return True
            if o2 in tapCong and o1 == moveCell(o2, huongRaNgoai):
                return True
            return False

        vungHole = [oUngVien]
        hangDoi = deque([oUngVien])
        while len(hangDoi) > 0:
            o = hangDoi.popleft()
            for oKe in getNeighbors4(o):
                if laCanhBiCam(o, oKe):
                    continue
                if oKe not in banDoNho:
                    return vungHole, False
                trangThai = self.getCellState(oKe)
                if trangThai == 'unknown':
                    return vungHole, False
                if trangThai == 'free-uncovered' and oKe not in vungHole:
                    vungHole.append(oKe)
                    hangDoi.append(oKe)
        return vungHole, True

    def detectHole(self, boiCanh, huongSeQuay = None, vungGioiHan = None):
        banDoNho = self.buildLocalMap()
        danhSachTimDuoc = []
        for (ben, oUngVien) in self.findHoleCandidates(boiCanh, huongSeQuay):
            ketQuaCong = self.buildGate(oUngVien)
            if ketQuaCong is None:
                continue
            doDaiCong, danhSachOCuaCong = ketQuaCong
            vungHole, laHoleThat = self.verifyHoleBFS(oUngVien, danhSachOCuaCong, banDoNho)
            if laHoleThat:
                if vungGioiHan is not None:
                    if any(o not in vungGioiHan for o in vungHole):
                        continue
                diemUuTien = 0 if ben == 'L' else 1
                danhSachTimDuoc.append((len(vungHole), diemUuTien, vungHole, oUngVien, doDaiCong))
        if len(danhSachTimDuoc) == 0:
            return None
        danhSachTimDuoc.sort(key = lambda x: (x[0], x[1]))
        chonDuoc = danhSachTimDuoc[0]
        return chonDuoc[2], chonDuoc[3], chonDuoc[4]

    # =====================================================================
    # Theta* đa đích (36)–(38)
    # =====================================================================
    # vungChoPhep mặc định = self.covered (giống ACM gốc)
    def canGoStraight(self, A, B, vungChoPhep = None):
        if vungChoPhep is None:
            vungChoPhep = self.covered
        dong0, cot0 = A
        dong1, cot1 = B
        dDong = dong1 - dong0
        dCot = cot1 - cot0
        danhSachT = {0.0, 1.0}
        for k in range(min(dong0, dong1), max(dong0, dong1) + 1):
            if dDong != 0:
                for bien in (k - 0.5, k + 0.5):
                    t = (bien - dong0) / dDong
                    if 0 < t < 1:
                        danhSachT.add(t)
        for k in range(min(cot0, cot1), max(cot0, cot1) + 1):
            if dCot != 0:
                for bien in (k - 0.5, k + 0.5):
                    t = (bien - cot0) / dCot
                    if 0 < t < 1:
                        danhSachT.add(t)
        danhSachT = sorted(danhSachT)
        diemKiemTra = list(danhSachT)
        for i in range(len(danhSachT) - 1):
            diemKiemTra.append((danhSachT[i] + danhSachT[i + 1]) / 2)
        saiSo = 1e-7
        for t in diemKiemTra:
            dongThuc = dong0 + dDong * t
            cotThuc = cot0 + dCot * t
            dongDau = math.ceil(dongThuc - 0.5 - saiSo)
            dongCuoi = math.floor(dongThuc + 0.5 + saiSo)
            cotDau = math.ceil(cotThuc - 0.5 - saiSo)
            cotCuoi = math.floor(cotThuc + 0.5 + saiSo)
            for dong in range(dongDau, dongCuoi + 1):
                for cot in range(cotDau, cotCuoi + 1):
                    if (dong, cot) not in vungChoPhep:
                        return False
        return True

    # vungChoPhep mặc định = shared.traversable() (covered trừ ô robot hỏng, quy tắc 6)
    def thetaStar(self, dichDen, vungChoPhep = None):
        if vungChoPhep is None:
            vungChoPhep = self.shared.traversable()
        if self.pos in dichDen:
            return [self.pos]
        danhSachDich = list(dichDen)

        def uocLuong(o):
            nhoNhat = None
            for dich in danhSachDich:
                d = math.hypot(o[0] - dich[0], o[1] - dich[1])
                if nhoNhat is None or d < nhoNhat:
                    nhoNhat = d
            return nhoNhat

        batDau = self.pos
        chiPhi = {batDau: 0.0}
        oCha = {batDau: batDau}
        hangDoiUuTien = [(uocLuong(batDau), batDau)]
        daXet = set()
        while len(hangDoiUuTien) > 0:
            _, o = heapq.heappop(hangDoiUuTien)
            if o in daXet:
                continue
            if o in dichDen:
                duongDi = [o]
                while oCha[duongDi[-1]] != duongDi[-1]:
                    duongDi.append(oCha[duongDi[-1]])
                duongDi.reverse()
                return duongDi
            daXet.add(o)
            for dDong in (-1, 0, 1):
                for dCot in (-1, 0, 1):
                    if dDong == 0 and dCot == 0:
                        continue
                    oKe = (o[0] + dDong, o[1] + dCot)
                    if oKe in daXet or oKe not in vungChoPhep:
                        continue
                    if dDong != 0 and dCot != 0:
                        if (o[0] + dDong, o[1]) not in vungChoPhep:
                            continue
                        if (o[0], o[1] + dCot) not in vungChoPhep:
                            continue
                    cha = oCha[o]
                    if self.canGoStraight(cha, oKe, vungChoPhep):
                        chiPhiMoi = chiPhi[cha] + math.hypot(oKe[0] - cha[0], oKe[1] - cha[1])
                        chaMoi = cha
                    else:
                        chiPhiMoi = chiPhi[o] + math.hypot(dDong, dCot)
                        chaMoi = o
                    chiPhiCu = chiPhi.get(oKe, float('inf'))
                    if chiPhiMoi < chiPhiCu - 1e-12:
                        chiPhi[oKe] = chiPhiMoi
                        oCha[oKe] = chaMoi
                        heapq.heappush(hangDoiUuTien, (chiPhiMoi + uocLuong(oKe), oKe))
        return None

    # =====================================================================
    # Giao thức với điều phối: forceStep, stepTo
    # =====================================================================
    # quy tắc 9: điều phối dời robot (nhường đường). Chỉ cập nhật pos, heading, đường đi riêng. KHÔNG yield
    # ko phát hiện cặp. Heading luôn giữ là hướng trục (quy tắc 8); góc trong path có thể là góc chéo
    def forceStep(self, o):
        goc = getStepAngle(self.pos, o)
        self.turnToAngle(goc)
        self.moves.append((self.pos, o, 'forced'))
        for ten, buoc in BUOC_DI.items():
            if buoc == (o[0] - self.pos[0], o[1] - self.pos[1]):
                self.heading = ten
        self.pos = o
        self.trace.append(o)
        self.path.append((o[0], o[1], goc))

    # áp dụng bước đã được chấp nhận (quy tắc 4: KHÔNG tự thêm covered, KHÔNG tự xóa cặp)
    def applyStep(self, o, kind):
        if kind == Kind.UNCOVERED:                       # (18)(44): điều phối đã thêm o vào covered
            goc = getStepAngle(self.pos, o)
            self.turnToAngle(goc)                        # ko đổi gì khi heading đã khớp (trường hợp bình thường)
            for ten, buoc in BUOC_DI.items():
                if buoc == (o[0] - self.pos[0], o[1] - self.pos[1]):
                    self.heading = ten
            self.moves.append((self.pos, o, 'cover'))
            self.pos = o
            self.trace.append(o)
            self.path.append((o[0], o[1], goc))
        else:                                            # (42): quay lui ko đổi C_cov, path chỉ ghi đỉnh Theta*
            self.moves.append((self.pos, o, 'bt'))
            self.pos = o
            self.trace.append(o)

    # 1 bước = 1 lần yield. Trả True nếu đã tới ô o
    # False nếu phải bỏ bước này: ô đã bị robot khác phủ (X1_LOST), hoặc Response có replan = True
    # (GOAL_TAKEN, GOAL_DEAD, ABORT, YIELDED, OCCUPIED + replan) -> người gọi tính lại từ self.pos
    # OCCUPIED / CROSSING / LOCKED (replan = False): đề xuất lại CÙNG ô ở bước sau
    def stepTo(self, o, kind, mode, v, theta, goal = None, path = ()):
        while True:
            if kind == Kind.UNCOVERED and o in self.covered:
                return False                      # ô vừa bị robot khác phủ (hợp đồng: UNCOVERED chỉ vào ô chưa phủ)
            it = Intent(robotId = self.robotId, kind = kind, target = o, mode = mode,
                        v = float(v), theta = float(theta), goal = goal, path = tuple(path))
            resp = yield it
            self.lastResp = resp
            if resp.ok:
                self.applyStep(o, kind)
                return True
            self.totalWait = self.totalWait + 1
            if resp.reason == Reason.ABORT:
                self.abortFlag = True
            if resp.replan:
                return False
            if kind == Kind.UNCOVERED and (resp.reason == Reason.X1_LOST or o in self.covered):
                return False

    # (39)(40)(41): đi theo đường Theta* từng ô một. True nếu tới cuối đường,
    # False nếu bị buộc lập lại (cặp bị xóa / replan / bị nhường đường / ABORT, xem self.abortFlag)
    # mode: BACKTRACK (kèm goal = c_b), HOLE (quay lui cục bộ), RETURN (về q_resume)
    def followPath(self, duongDi, goal = None, mode = Mode.BACKTRACK):
        self.abortFlag = False
        if len(duongDi) < 2:
            return True
        self.mode = mode
        cacDoan = [splitSegmentToCells(duongDi[k], duongDi[k + 1])[1:] for k in range(len(duongDi) - 1)]
        doDaiDoan = [math.hypot(duongDi[k + 1][0] - duongDi[k][0], duongDi[k + 1][1] - duongDi[k][1])
                     for k in range(len(duongDi) - 1)]
        for k in range(len(duongDi) - 1):
            a, b = duongDi[k], duongDi[k + 1]
            if self.pos != a:
                return False
            goc = math.atan2(b[0] - a[0], b[1] - a[1])
            alpha = abs(normalizeAngle(goc - self.path[-1][2]))
            self.turnToAngle(goc)                                   # NT(P) giữ nguyên như ACM
            cells = cacDoan[k]
            conLaiSau = sum(doDaiDoan[k + 1:])
            phanSau = tuple(c for doan in cacDoan[k + 1:] for c in doan)
            for idx in range(len(cells)):
                if goal is not None and not self.shared.goalAlive(goal):
                    self.cancelledBacktracks = self.cancelledBacktracks + 1   # mọi cặp tại c^b đã bị phủ
                    self.flushVertex(goc)
                    return False
                v = math.hypot(self.pos[0] - b[0], self.pos[1] - b[1]) + conLaiSau
                ok = yield from self.stepTo(cells[idx], Kind.TRAVERSE, mode, v,
                                            alpha if idx == 0 else 0.0, goal,
                                            tuple(cells[idx:]) + phanSau)
                if not ok:
                    self.flushVertex(goc)
                    return False
            self.path.append((b[0], b[1], goc))
        return True

    # đang dở đoạn thì bị ngắt: ghi vị trí hiện tại làm đỉnh để L(P) vẫn đúng
    def flushVertex(self, goc):
        if self.pos != (self.path[-1][0], self.path[-1][1]):
            self.path.append((self.pos[0], self.pos[1], goc))

    # (43)(44): từ c^b bước vào c^u, kết thúc quay lui, trở lại chế độ phủ
    # goal khác None: bước vào nhánh của quay lui toàn cục (mode BACKTRACK, goal = c_b, theo hợp đồng)
    # goal = None: quay lui cục bộ trong hole (mode HOLE)
    def enterBranch(self, oCanGhe, goal = None):
        buocCanDi = (oCanGhe[0] - self.pos[0], oCanGhe[1] - self.pos[1])
        huongMoi = None
        for ten, buoc in BUOC_DI.items():
            if buoc == buocCanDi:
                huongMoi = ten
        alpha = abs(normalizeAngle(GOC_CUA_HUONG[huongMoi] - self.path[-1][2]))
        v = max(1, self.measureDirection('F', self.pos, huongMoi))
        self.turnTo(huongMoi)
        mode = Mode.BACKTRACK if goal is not None else Mode.HOLE
        self.mode = mode
        ok = yield from self.stepTo(oCanGhe, Kind.UNCOVERED, mode, v, alpha, goal, ())
        return ok

    # =====================================================================
    # Quay lui toàn cục (Thuật toán 1, dòng 19–20)
    # =====================================================================
    # trả False nếu ko còn cặp nào, 'wait' nếu còn cặp nhưng chưa đi được (-> robot rảnh, idle),
    # True nếu đã vào nhánh (hoặc bị buộc lập lại), 'exhausted' nếu vào nhánh xong gặp hole mà q_resume cạn
    def globalBacktrack(self):
        sh = self.shared
        if len(sh.activePairs()) == 0:
            return False

        dauTien = True
        for _ in range(1000):
            cand = sh.planningPairs(self.robotId)        # (M10): đã lọc đặt chỗ, tabu, soonCovered, cặp mất
            if len(cand) == 0:
                return 'wait'
            dichDen = {c_b for (c_b, _) in cand}
            sig = (self.pos, len(self.covered), frozenset(dichDen), frozenset(sh.failedCells))
            if sig == self._unreachSig:
                return 'wait'
            duongDi = self.thetaStar(dichDen, sh.traversable())
            if duongDi is None:                          # KHÔNG xóa L (quy tắc 10): đội còn cần các cặp này
                self._unreachSig = sig
                self.unreachable = self.unreachable + 1
                return 'wait'
            if dauTien:
                self.soLanQuayLuiToanCuc = self.soLanQuayLuiToanCuc + 1
                dauTien = False
            goal = duongDi[-1]
            toiNoi = yield from self.followPath(duongDi, goal, Mode.BACKTRACK)
            self.abortFlag = False                       # ABORT / GOAL_*: lập lại, planningPairs đã loại đích tabu
            if not toiNoi:
                continue
            cap = sh.firstPairAt(self.pos)               # nhiều cặp cùng c^b -> cặp xuất hiện đầu tiên
            if cap is None:
                continue                                 # nhánh vừa bị robot khác phủ -> lập lại
            oCanGhe = cap[1]
            break
        else:
            return 'wait'

        ok = yield from self.enterBranch(oCanGhe, goal)
        self.mode = Mode.COVER
        if not ok:
            return True
        self.findBacktrackPairs()
        hole = self.detectHole('forward')
        if hole is not None:
            daCan = yield from self.coverHole(hole[0], hole[1], hole[2])
            if daCan:
                return 'exhausted'
        return True

    # =====================================================================
    # Bao phủ thẳng (13)–(18)
    # =====================================================================
    def runStraight(self, huongChon):
        self.mode = Mode.COVER
        dauTien = True
        if huongChon != 'F':
            self.turnTo(turnRobot(self.heading, huongChon))
        while True:
            self.demVongLap = self.demVongLap + 1
            self.findBacktrackPairs()                 # quy tắc 7: SAU khi bước được chấp nhận (Bổ đề 5.3)
            doDaiF = self.measureDirection('F')
            if doDaiF == 0:
                return None
            hole = self.detectHole('forward')
            if hole is not None:
                daCan = yield from self.coverHole(hole[0], hole[1], hole[2])
                if daCan:
                    return 'exhausted'
                self.mode = Mode.COVER
                continue
            o = self.getCellAt('F')
            theta = (math.pi / 2) if (dauTien and huongChon != 'F') else 0.0
            ok = yield from self.stepTo(o, Kind.UNCOVERED, Mode.COVER, doDaiF, theta, None, self.aheadCells())
            dauTien = False
            if not ok:
                continue                              # ô bị robot khác phủ -> đo lại ℓ_t

    # =====================================================================
    # Bao phủ hole (26)–(28)
    # =====================================================================
    def coverHole(self, vungHole, oUngVien, doDaiCong, khungCha = None):
        prev = self.mode
        r = yield from self.coverHoleBody(vungHole, oUngVien, doDaiCong, khungCha)
        self.mode = prev
        return r

    def coverHoleBody(self, vungHole, oUngVien, doDaiCong, khungCha):
        self.soHoleDaBaoPhu = self.soHoleDaBaoPhu + 1
        self.mode = Mode.HOLE
        vungHole = set(vungHole)
        if khungCha is None:
            khungCha = []

        capQuayLuiCucBo = []
        boHole = [False]                             # True khi nhận ABORT lúc quay lui cục bộ: rời hole

        def conPhaiGhe(o):
            return o in vungHole and o not in self.covered

        def demTrongHole(huongTuongDoi):
            soO = 0
            for i in range(1, int(math.floor(self.rho)) + 1):
                if conPhaiGhe(self.getCellAt(huongTuongDoi, i)):
                    soO = i
                else:
                    break
            return soO

        def oPhiaTruocTrongHole():
            ketQua = []
            for i in range(1, int(math.floor(self.rho)) + 1):
                o = self.getCellAt('F', i)
                if conPhaiGhe(o):
                    ketQua.append(o)
                else:
                    break
            return tuple(ketQua)

        def quetCapCucBo():
            oTrai = self.getCellAt('L')
            oPhai = self.getCellAt('R')
            oTruoc = self.getCellAt('F')
            buoc = BUOC_DI[self.heading]
            danhSachXet = [
                (oTrai, [moveCell(oTrai, buoc), moveCell(oTrai, buoc, -1), oTruoc]),
                (oPhai, [moveCell(oPhai, buoc), moveCell(oPhai, buoc, -1), oTruoc]),
            ]
            for (oTrong, danhSachOChan) in danhSachXet:
                if not conPhaiGhe(oTrong):
                    continue
                coOChan = False
                for oChan in danhSachOChan:
                    if not conPhaiGhe(oChan):
                        coOChan = True
                if coOChan and (self.pos, oTrong) not in capQuayLuiCucBo:
                    capQuayLuiCucBo.append((self.pos, oTrong))

        # cặp mới phát hiện trong hole chỉ dùng cục bộ: bỏ cặp có c_u trong vungCuaMinh / trong hole cha,
        # phần còn lại mới ghi vào L chung (addPairs, ko sửa shared.L trực tiếp)
        def ghiCapMoiVaoL(vungCuaMinh):
            capMoi = []
            for cap in self.computeBacktrackPairs():
                if vungCuaMinh is not None and cap[1] in vungCuaMinh:
                    continue
                trongHoleCha = False
                for (vungCha, _) in khungCha:
                    if cap[1] in vungCha:
                        trongHoleCha = True
                if not trongHoleCha:
                    capMoi.append(cap)
            if len(capMoi) > 0:
                self.shared.addPairs(self.robotId, capMoi)

        def ghiCapCucBo():
            ghiCapMoiVaoL(vungHole)
            quetCapCucBo()
            for (_, quetCha) in khungCha:
                quetCha()

        def ghiCapKhiDiTheoCong():
            ghiCapMoiVaoL(None)
            for (_, quetCha) in khungCha:
                quetCha()

        def phatHienHoleCon(boiCanh, huongSeQuay = None):
            return self.detectHole(boiCanh, huongSeQuay, vungGioiHan = vungHole)

        def chuiVaoHoleCon(hole):
            return (yield from self.coverHole(hole[0], hole[1], hole[2],
                                              khungCha = [(vungHole, quetCapCucBo)] + khungCha))

        # ---- đi tới cổng, vào hole ----
        buocTien = BUOC_DI[self.heading]
        soODiThangDuoc = self.measureDirection('F')
        oSauCong = moveCell(self.pos, buocTien, doDaiCong)
        thoaDieuKien26 = (doDaiCong > 1
                          and soODiThangDuoc == doDaiCong - 1
                          and self.isBlocked(oSauCong))
        if thoaDieuKien26:
            self.soLanDungDieuKien26 = self.soLanDungDieuKien26 + 1
            for k in range(1, doDaiCong):
                o = moveCell(self.pos, buocTien)
                ok = yield from self.stepTo(o, Kind.UNCOVERED, Mode.HOLE, doDaiCong - k, 0.0, None, self.aheadCells())
                if not ok:
                    return False                      # bị robot khác phủ mất ô / replan -> bỏ, đo lại
                ghiCapKhiDiTheoCong()
            oChuiVao = moveCell(oUngVien, buocTien, doDaiCong - 1)
        else:
            oChuiVao = oUngVien
        viTriQuayVe = self.pos
        huongQuayVe = self.heading

        huongChuiVao = None
        buocCanDi = (oChuiVao[0] - self.pos[0], oChuiVao[1] - self.pos[1])
        for ten, buoc in BUOC_DI.items():
            if buoc == buocCanDi:
                huongChuiVao = ten
        alpha = abs(normalizeAngle(GOC_CUA_HUONG[huongChuiVao] - self.path[-1][2]))
        self.turnTo(huongChuiVao)
        ok = yield from self.stepTo(oChuiVao, Kind.UNCOVERED, Mode.HOLE, max(1, demTrongHole('F')), alpha,
                                    None, oPhiaTruocTrongHole())
        if not ok:
            return False

        # ---- quét bên trong hole (cùng khung logic với run/runStraight/globalBacktrack) ----
        def runStraightLocal(huongChon):
            if huongChon != 'F':
                self.turnTo(turnRobot(self.heading, huongChon))
            soBuoc = 0
            while soBuoc < 20000:
                soBuoc = soBuoc + 1
                ghiCapCucBo()
                if not conPhaiGhe(self.getCellAt('F')):
                    return None
                hole = phatHienHoleCon('forward')
                if hole is not None:
                    daCan = yield from chuiVaoHoleCon(hole)
                    if daCan:
                        return 'exhausted'
                    continue
                o = self.getCellAt('F')
                ok = yield from self.stepTo(o, Kind.UNCOVERED, Mode.HOLE, demTrongHole('F'), 0.0,
                                            None, oPhiaTruocTrongHole())
                if not ok:
                    return None
                capQuayLuiCucBo[:] = [(b, u) for (b, u) in capQuayLuiCucBo if u != self.pos]
            return None

        def quayLuiCucBo():
            capQuayLuiCucBo[:] = [(b, u) for (b, u) in capQuayLuiCucBo if conPhaiGhe(u)]
            if len(capQuayLuiCucBo) == 0:
                return False
            dichDen = {b for (b, _) in capQuayLuiCucBo}
            vungDuocDi = {o for o in vungHole if o in self.covered}
            vungDuocDi.add(self.pos)
            duongDi = self.thetaStar(dichDen, vungDuocDi)
            if duongDi is None:
                capQuayLuiCucBo[:] = []
                return False
            self.soLanQuayLuiCucBo = self.soLanQuayLuiCucBo + 1
            toiNoi = yield from self.followPath(duongDi, None, Mode.HOLE)
            if not toiNoi:
                if self.abortFlag:
                    # ABORT: ghi các cặp cục bộ còn mở vào L chung (robot khác sẽ phủ) rồi rời hole
                    self.abortFlag = False
                    conMo = [(b, u) for (b, u) in capQuayLuiCucBo if b in self.covered and u not in self.covered]
                    if len(conMo) > 0:
                        self.shared.addPairs(self.robotId, conMo)
                    capQuayLuiCucBo[:] = []
                    boHole[0] = True
                    return False
                return True
            oCanGhe = None
            for (b, u) in capQuayLuiCucBo:
                if b == self.pos and oCanGhe is None:
                    oCanGhe = u
            if oCanGhe is None:
                return True
            ok = yield from self.enterBranch(oCanGhe)
            self.mode = Mode.HOLE
            if not ok:
                return True
            ghiCapCucBo()
            hole = phatHienHoleCon('forward')
            if hole is not None:
                daCan = yield from chuiVaoHoleCon(hole)
                if daCan:
                    return 'exhausted'
            return True

        ghiCapCucBo()
        demVong = 0
        while demVong < 20000 and not boHole[0]:
            demVong = demVong + 1
            doDai = {h: demTrongHole(h) for h in ('F', 'L', 'R')}
            danhSachHuong = [h for h in ('F', 'L', 'R') if doDai[h] > 0]

            if len(danhSachHuong) > 0:
                huongChon = self.chooseDirection(doDai, danhSachHuong)
                if 'F' not in danhSachHuong and huongChon in ('L', 'R'):
                    hole = phatHienHoleCon('turn', huongChon)
                    if hole is not None:
                        daCan = yield from chuiVaoHoleCon(hole)
                        if daCan:
                            while len(capQuayLuiCucBo) > 0:
                                r = yield from quayLuiCucBo()
                                if r != 'exhausted':
                                    break
                        continue
                ketQua = yield from runStraightLocal(huongChon)
                if ketQua == 'exhausted':
                    while len(capQuayLuiCucBo) > 0:
                        r = yield from quayLuiCucBo()
                        if r != 'exhausted':
                            break
            elif len(capQuayLuiCucBo) > 0:
                ketQua = yield from quayLuiCucBo()
                if not ketQua:
                    break
                while ketQua == 'exhausted' and len(capQuayLuiCucBo) > 0:
                    ketQua = yield from quayLuiCucBo()
            else:
                break

        # ---- kiểm tra q_resume còn việc không ----
        conViec = False
        for huongTuongDoi in ('F', 'L', 'R'):
            huongThat = getAbsoluteDirection(huongQuayVe, huongTuongDoi)
            oKe = moveCell(viTriQuayVe, BUOC_DI[huongThat])
            if self.isFreeUncovered(oKe, viTriQuayVe):
                conViec = True
        if not conViec:
            self.soLanResumeCan = self.soLanResumeCan + 1
            return True

        for _ in range(50):
            if self.pos == viTriQuayVe:
                break
            duongVe = self.thetaStar({viTriQuayVe}, self.shared.traversable())
            if duongVe is None:
                return True
            yield from self.followPath(duongVe, None, Mode.RETURN)
            if self.abortFlag:                        # ABORT khi về q_resume -> coi q_resume đã cạn
                self.abortFlag = False
                self.soLanResumeCan = self.soLanResumeCan + 1
                return True
        if self.pos != viTriQuayVe:
            return True
        self.turnTo(huongQuayVe)
        return False

    # =====================================================================
    # Vòng lặp chính (Thuật toán 1) — generator
    # =====================================================================
    # sau khi q_resume cạn: while L != ∅ and globalBacktrack() == 'exhausted'
    def drainBacktrack(self):
        while len(self.shared.activePairs()) > 0:
            r = yield from self.globalBacktrack()
            if r != 'exhausted':
                break

    # quy tắc 10: hết việc -> STAY idle; vòng lặp ngoài kiểm tra lại planningPairs mỗi bước
    def idleStep(self):
        self.mode = Mode.WAIT
        yield makeStayIntent(self.robotId, Mode.WAIT, idle = True)

    def behavior(self):
        # xử lý riêng ô sau lưng tại c0 (Thuật toán 1, dòng 8–15)
        doDai, danhSachHuong = self.getFeasibleDirections()
        oPhiaSau = self.getCellAt('B')
        if self.isFreeUncovered(oPhiaSau):
            if len(danhSachHuong) > 0:
                self.shared.addPairs(self.robotId, [(self.pos, oPhiaSau)])
            else:
                self.turnTo(turnRobot(self.heading, 'B'))
                doDai, danhSachHuong = self.getFeasibleDirections()
        self.findBacktrackPairs()

        while True:
            self.demVongLap = self.demVongLap + 1
            doDai, danhSachHuong = self.getFeasibleDirections()

            if len(danhSachHuong) > 0:
                self.mode = Mode.COVER
                huongChon = self.selectDirection(doDai, danhSachHuong)
                if 'F' not in danhSachHuong and huongChon in ('L', 'R'):
                    hole = self.detectHole('turn', huongChon)
                    if hole is not None:
                        daCan = yield from self.coverHole(hole[0], hole[1], hole[2])
                        if daCan:
                            yield from self.drainBacktrack()
                        continue
                ketQua = yield from self.runStraight(huongChon)
                if ketQua == 'exhausted':
                    yield from self.drainBacktrack()
            else:
                # At = ∅: quay lui nếu còn cặp, ngược lại rảnh (STAY idle): robot khác có thể mở cặp mới
                if len(self.shared.activePairs()) > 0:
                    r = yield from self.globalBacktrack()
                    while r == 'exhausted' and len(self.shared.activePairs()) > 0:
                        r = yield from self.globalBacktrack()
                    if r is True or r == 'exhausted':
                        continue
                yield from self.idleStep()

    # quy tắc 1: điều phối gọi next(gen) 1 lần lấy Intent đầu, sau đó gen.send(resp) mỗi bước
    def run(self):
        yield from self.behavior()

    # =====================================================================
    def getResult(self):
        tong = 0.0
        for i in range(len(self.path) - 1):
            tong += math.hypot(self.path[i + 1][0] - self.path[i][0], self.path[i + 1][1] - self.path[i][1])
        soLanQuay = 0
        for i in range(len(self.path) - 1):
            if abs(normalizeAngle(self.path[i + 1][2] - self.path[i][2])) > 1e-9:
                soLanQuay += 1
        return {
            'id': self.robotId,
            'path': self.path,
            'trace': self.trace,
            'moves': self.moves,
            'covered': set(self.shared.coveredBy[self.robotId]),
            'L(P)': tong,
            'NT(P)': soLanQuay,
            'global_backtracks': self.soLanQuayLuiToanCuc,
            'holes_covered': self.soHoleDaBaoPhu,
            'resume_exhausted': self.soLanResumeCan,
            'local_backtracks': self.soLanQuayLuiCucBo,
            'cond26': self.soLanDungDieuKien26,
            'wait_steps': self.totalWait,
            'cancelled_backtracks': self.cancelledBacktracks,
            'unreachable': self.unreachable,
        }
