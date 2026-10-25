# vẽ kết quả: mỗi robot 1 màu, ô do robot nào phủ tô nhạt màu robot đó, ô robot hỏng đánh dấu X
# cần matplotlib: pip install matplotlib

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import to_rgb

MAU_ROBOT = ['tab:blue', 'tab:orange', 'tab:green', 'tab:red', 'tab:purple',
             'tab:brown', 'tab:pink', 'tab:olive', 'tab:cyan', 'tab:gray']


def plotRun(grid, robots, shared, tenFile, tieuDe = ''):
    if isinstance(robots, dict):
        robots = [robots[k] for k in sorted(robots)]
    soDong, soCot = len(grid), len(grid[0])

    # nền: vật cản đen, ô trống chưa phủ xám nhạt, ô đã phủ tô nhạt màu robot phủ nó
    anh = [[(1.0, 1.0, 1.0)] * soCot for _ in range(soDong)]
    for dong in range(soDong):
        for cot in range(soCot):
            if grid[dong][cot] == 1:
                anh[dong][cot] = (0.15, 0.15, 0.15)
            elif (dong, cot) not in shared.covered:
                anh[dong][cot] = (0.8, 0.8, 0.8)
    for k, cacO in shared.coveredBy.items():
        mau = to_rgb(MAU_ROBOT[k % len(MAU_ROBOT)])
        mauNhat = tuple(0.7 + 0.3 * c for c in mau)
        for (dong, cot) in cacO:
            anh[dong][cot] = mauNhat

    hinh, truc = plt.subplots(figsize = (max(5, soCot * 0.35), max(4, soDong * 0.35)))
    truc.imshow(anh, origin = 'upper')
    for robot in robots:
        mau = MAU_ROBOT[robot.robotId % len(MAU_ROBOT)]
        dong = [p[0] for p in robot.path]
        cot = [p[1] for p in robot.path]
        truc.plot(cot, dong, '-', color = mau, linewidth = 1.5, label = 'robot %d' % robot.robotId)
        truc.plot(cot[0], dong[0], 'o', color = mau, markersize = 8)
        truc.plot(cot[-1], dong[-1], 's', color = mau, markersize = 8)
    for (dong, cot) in shared.failedCells:
        truc.plot(cot, dong, 'kx', markersize = 12, markeredgewidth = 3)
    truc.set_xticks([])
    truc.set_yticks([])
    truc.set_title(tieuDe)
    truc.legend(loc = 'upper left', bbox_to_anchor = (1.01, 1.0), fontsize = 8)
    hinh.tight_layout()
    hinh.savefig(tenFile, dpi = 130)
    plt.close(hinh)
