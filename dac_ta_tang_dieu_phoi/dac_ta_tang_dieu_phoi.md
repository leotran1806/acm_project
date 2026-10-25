# ĐẶC TẢ TẦNG ĐIỀU PHỐI — MULTI-ACM (v1)

> **Người phụ trách:** Kiên (tầng điều phối) · **Ghép với:** tầng robot ACM (Phát)
> **Bám theo:** `ACM for Multi-Robot v1.pdf` (**[ĐX]**), bản thảo ACM (**[ACM]**, số công thức theo bản 24/8/2026), BoB (**[BoB]**), UAV (**[UAV]**)
> **Trạng thái kiểm chứng:** toàn bộ đặc tả này đã được cài thành bản mẫu Python và chạy:
> - 29 kiểm thử đơn vị và kịch bản (mục 12): **đạt hết**;
> - 4.800 lần chạy ngẫu nhiên trên **code cuối cùng** (mê cung hành lang 1 ô, bản đồ thanh kiểu BoB, 1–8 robot, khoảng 40% lần chạy có robot hỏng): **mọi lần đều dừng, phủ đủ vùng tới được, không va chạm**.
>
> ⚠️ Dùng nội bộ nhóm, repo **private**, không public.

---

## Mục lục

0. [Đọc nhanh: 10 quyết định thiết kế](#0-đọc-nhanh-10-quyết-định-thiết-kế)
1. [Ranh giới hai tầng: ai làm gì](#1-ranh-giới-hai-tầng)
2. [Kiến trúc thư mục và liên kết giữa các file](#2-kiến-trúc-thư-mục)
3. [Hợp đồng giao tiếp `protocol.py`](#3-hợp-đồng-giao-tiếp-protocolpy)
4. [Dữ liệu chung `shared_state.py`](#4-dữ-liệu-chung-shared_statepy)
5. [Vòng lặp một bước `coordinator.py`](#5-vòng-lặp-một-bước-coordinatorpy)
6. [Xung đột và ưu tiên `conflict.py`](#6-xung-đột-và-ưu-tiên-conflictpy)
7. [Chống kẹt `deadlock.py`](#7-chống-kẹt-deadlockpy)
8. [Điều kiện dừng, cặp mất, robot hỏng](#8-điều-kiện-dừng-cặp-mất-robot-hỏng)
9. [Bất biến `invariants.py`](#9-bất-biến-invariantspy)
10. [Cấu hình `config.py`](#10-cấu-hình-configpy)
11. [Robot giả lập để test khi chưa có ACM](#11-robot-giả-lập)
12. [Kiểm thử](#12-kiểm-thử)
13. [Thứ tự code và checklist ghép với tầng robot](#13-thứ-tự-code-và-checklist-ghép)
14. [Chỗ lệch so với ĐX — cần báo cô](#14-chỗ-lệch-so-với-đx)
15. [Hạn chế đã biết](#15-hạn-chế-đã-biết)

---

## 0. Đọc nhanh: 10 quyết định thiết kế

| # | Quyết định | Lý do |
|---|---|---|
| 1 | Robot là **generator**: `yield Intent` → nhận `Response` qua `send()`. **1 lần send = 1 bước thời gian** | Giữ gần nguyên code `run()` / `runStraight()` / `coverHole()` của Phase 1; không phải viết lại thành máy trạng thái |
| 2 | **Chỉ tầng điều phối ghi** dữ liệu chung (vị trí, `covered`, xóa cặp, đặt chỗ). Robot chỉ được **thêm cặp** (`add_pairs`) | Không bao giờ có hai bên cùng sửa một thứ → không lệch trạng thái |
| 3 | Mọi robot đề xuất trên **cùng một trạng thái**; trạng thái chỉ đổi ở pha cập nhật | Thay cho "ảnh chụp đầu bước" [UAV §9.2] mà không cần sao chép dữ liệu |
| 4 | Chia bước di chuyển thành 2 loại: **UNCOVERED** (vào ô chưa phủ) và **TRAVERSE** (đi trên ô đã phủ) | Mọi robot luôn đứng trên ô **đã phủ** ⇒ bước UNCOVERED **chỉ có thể** xung đột kiểu X1. Phần khó chỉ còn ở TRAVERSE |
| 5 | **Luật bảo thủ:** không được bước vào ô đang có robot đứng (kể cả robot đó sắp rời đi) | Bao luôn xung đột đổi chỗ (X2); bảo đảm không bao giờ va chạm; đổi lại robot đi nối đuôi cách nhau 1 ô |
| 6 | Ưu tiên theo bộ ba [ĐX] chuẩn hóa thành khóa $(-v, \theta, ID)$, **nhỏ hơn thắng**; duyệt tham lam theo khóa | Đúng ví dụ $r_3 > r_2 > r_1$ của ĐX; robot không xung đột không bị ảnh hưởng |
| 7 | Đích quay lui được **đặt chỗ** khi robot đề xuất đích mới; tranh cùng đích (X4) so ưu tiên | [ĐX IV.3] + [BoB (5)] |
| 8 | Cặp chỉ bị xóa khi **$c^u$ được phủ** (bởi bất kỳ robot nào), **không** xóa khi robot tới $c^b$ | Giữ Bổ đề 5.1 của [ACM]; sửa câu chữ [ĐX IV.3] (mục 14) |
| 9 | Chống kẹt 4 nấc: **R0** tránh robot hỏng → **R1** nhường đường + **khóa** → **R2a** chuyển đích → **R2b** bỏ đích | Mỗi nấc được thêm vì stress test tìm ra một kiểu kẹt cụ thể (mục 7) |
| 10 | Điều kiện dừng: mọi robot sống **rảnh** + mọi cặp còn mở đều **không tới được**. Cặp "mất" **chỉ kết luận lúc dừng** | Robot khác có thể phủ thêm ô và mở lại đường tới cặp tưởng đã mất (lỗi tìm được khi test) |

---

## 1. Ranh giới hai tầng

```
┌────────────────────────── TẦNG ĐIỀU PHỐI (Kiên) ──────────────────────────┐
│ coordinator.py  : vòng lặp 5 bước ĐX, gọi các module dưới, resume robot    │
│ conflict.py     : X1, X3/X2, X2', X4, khóa ưu tiên, kiểm tra hợp đồng      │
│ deadlock.py     : R0, R1 + khóa, R2a, R2b                                   │
│ shared_state.py : covered, cặp quay lui chung, đặt chỗ, vị trí, robot hỏng │
│ invariants.py, config.py, grid_utils.py, simulator.py, robots/(giả lập)    │
└──────────────▲───────────────────────────────────────────┬────────────────┘
       Intent  │ (yield)                      Response (send) │
┌──────────────┴───────────────────────────────────────────▼────────────────┐
│ TẦNG ROBOT (Phát): acm_robot.py — ACM_LOS_FINAL.py viết lại thành generator │
│ chọn hướng (13)–(17), cặp quay lui (29)–(32), hole (21)–(28), Theta* (36)–(44)│
└────────────────────────────────────────────────────────────────────────────┘
                 Cả hai cùng import protocol.py (hợp đồng chung)
```

| Việc | Tầng robot | Tầng điều phối |
|---|---|---|
| Quyết định đi đâu (chọn hướng, hole, chọn đích, Theta\*) | ✅ | ❌ |
| Tính $v$, $\theta$, `path`, `goal` cho Intent | ✅ | ❌ |
| Phát hiện cặp quay lui mới, gọi `add_pairs` | ✅ | ❌ |
| Cập nhật `pos`, heading, đường đi riêng ($L(P)$, $NT(P)$) | ✅ | ❌ |
| Cập nhật vị trí chung, `covered`, `covered_by`, **xóa cặp** | ❌ | ✅ |
| Phát hiện và giải xung đột, so ưu tiên | ❌ | ✅ |
| Đặt chỗ / nhả đích quay lui | ❌ | ✅ |
| Chống kẹt, dời robot (`force_step`) | ❌ (chỉ thực hiện) | ✅ |
| Robot hỏng, điều kiện dừng, bất biến | ❌ | ✅ |

---

## 2. Kiến trúc thư mục

```
multi_acm/
├── __init__.py
├── protocol.py        # HỢP ĐỒNG 2 tầng: Cell, Mode, Kind, Reason, Intent, Response, RobotProtocol
│                      #   is_diagonal(), is_neighbor8(). KHÔNG đặt tên types.py (trùng thư viện chuẩn)
├── config.py          # CoordConfig: goal_rule, deadlock_K, tabu_steps, lock_max_steps,
│                      #   max_steps, check_invariants, filter_near_cover
├── grid_utils.py      # N4, N8, neighbors8_no_corner_cut(), bfs_reach(), bfs_path_to()
├── shared_state.py    # SharedState: positions, modes, covered, covered_by, pairs (L chung),
│                      #   lost_pairs, reserved/goal_owner, failed/failed_cells, tabu, soon_covered
│                      #   + add_pairs() [robot được gọi], planning_pairs(), goal_alive(),
│                      #   first_pair_at(), traversable(), delete_pairs_with_cu(), reserve(), release()
├── conflict.py        # ContractError, validate_intent(), move_key(), goal_key(),
│                      #   resolve_goals() [X4 + đặt chỗ], resolve_moves() [X1, X3/X2, X2', khóa],
│                      #   turn_angle()
├── deadlock.py        # DeadlockManager: wait/blocker, update_waits(), resolve() [R0,R1,R2a,R2b],
│                      #   yield_plan, forced_intent(), on_forced_result(), locks,
│                      #   locked_cells(), release_locks(), cancel(), pending
├── invariants.py      # InvariantError, check(): (M13), robot trên ô đã phủ, covered không giảm,
│                      #   covered ⊆ ô trống, bất biến cặp (35), đặt chỗ nhất quán
├── coordinator.py     # Coordinator: start(), step() [7 pha], run(fail_at),
│                      #   fail_robot(), unreachable_pairs(), _check_termination()
├── simulator.py       # parse(), free_cells(), c_acc(), random_bar_map(), run_simple()
├── metrics.py         # (sau) tỉ lệ phủ, ΣL(P), makespan, chồng lấn (UAV 15-16), lệch tải
├── viz.py             # (sau) vẽ mỗi robot 1 màu, GIF
├── robots/
│   ├── __init__.py
│   ├── simple_robot.py  # robot GIẢ LẬP tuân thủ hợp đồng -> test điều phối khi chưa có ACM
│   ├── goal_robot.py    # robot giả lập đi A->B -> test kẹt / nhường đường
│   └── acm_robot.py     # (tầng robot, Phát) ACM thật dạng generator
└── tests/
    ├── test_conflict.py   # đơn vị: ưu tiên, X1, X3, đổi chỗ, cắt chéo, X4, đặt chỗ, xóa cặp, hợp đồng
    ├── test_scenarios.py  # kịch bản: đối đầu hành lang, robot rảnh chắn đường, ngõ cụt, robot hỏng
    ├── test_random.py     # ngẫu nhiên: phủ 100% C_acc; bền vững khi robot hỏng
    └── stress.py          # mê cung 1 ô + 1–8 robot + robot hỏng (chạy tay, hàng nghìn lần)
```

**Liên kết import** (mũi tên = "import"; không được có vòng):

```
protocol  ◄── config (không import gì)
   ▲
   ├── grid_utils
   ├── shared_state
   ├── conflict ──────► shared_state, config, protocol
   ├── deadlock ──────► shared_state, config, grid_utils, protocol
   ├── invariants ────► shared_state
   ├── coordinator ───► conflict, deadlock, invariants, shared_state, config, grid_utils
   ├── simulator ─────► coordinator, shared_state, config, robots.*
   └── robots/* ──────► protocol, grid_utils, shared_state (CHỈ ĐỌC + add_pairs)
```

---

## 3. Hợp đồng giao tiếp `protocol.py`

### 3.1. Các kiểu liệt kê

| Kiểu | Giá trị | Ý nghĩa |
|---|---|---|
| `Mode` | COVER, HOLE, BACKTRACK, RETURN, WAIT, FAILED | Robot tự báo đang làm gì. RETURN = quay về $q_{resume}$. FAILED chỉ điều phối đặt |
| `Kind` | STAY | Đứng yên 1 bước |
| | UNCOVERED | Bước vào ô **chưa phủ**: quét, vào nhánh $c^u$ (43)(44), vào hole (28) |
| | TRAVERSE | Bước sang ô **đã phủ**: quay lui (39)–(42), về $q_{resume}$, quay lui cục bộ trong hole |
| `Reason` | X1_LOST, OCCUPIED, CROSSING, LOCKED | Bị từ chối di chuyển (không cần lập lại kế hoạch) |
| | GOAL_TAKEN, GOAL_DEAD, ABORT, YIELDED | Đi kèm `replan=True` (xem 3.4) |

### 3.2. `Intent` — robot gửi lên mỗi bước

| Trường | Kiểu | Bắt buộc | Định nghĩa chính xác |
|---|---|---|---|
| `robot_id` | int | ✅ | ID của robot gửi |
| `kind` | Kind | ✅ | Loại hành động |
| `target` | Cell / None | ✅ | Ô sẽ đứng ở $t+1$. `None` khi và chỉ khi STAY |
| `mode` | Mode | ✅ | Trạng thái hiện tại |
| `v` | float ≥ 0 | ✅ | [ĐX] Xem bảng 3.3 |
| `theta` | float trong $[0, \pi]$ | ✅ | [ĐX] Xem bảng 3.3 |
| `goal` | Cell / None | ✅ khi quay lui | $c^b$ đang nhắm tới. Phải giữ nguyên trên **mọi** bước của một lần quay lui, **kể cả bước vào nhánh** $c^b \to c^u$. `None` ở mọi chế độ khác |
| `path` | tuple[Cell] | ✅ khi TRAVERSE | Các ô **còn lại** sẽ đi qua, **gồm cả** `target`, **không gồm** ô hiện tại. Dùng cho khóa nhường đường và chọn ô né |
| `idle` | bool | ✅ | `True` **khi và chỉ khi** robot không còn việc: không hướng quét, `planning_pairs()` không cho đích nào tới được |
| `forced` | bool | ❌ | Chỉ điều phối đặt |

### 3.3. Cách tính $v$ và $\theta$ (thống nhất giữa hai tầng)

| Hành động | $v$ | $\theta$ |
|---|---|---|
| Quét, đi tiếp hướng F theo (17) | $\ell_t(F)$ theo (13) | $0$ |
| Quét, rẽ L/R theo (15)(16) | $\ell_t(a^*)$ | $\pi/2$ |
| Quét, quay đầu ở ô xuất phát (Thuật toán 1 dòng 12) | $\ell_t(B)$ | $\pi$ |
| Vào nhánh $c^b \to c^u$ | số ô trống chưa phủ liên tiếp từ $c^b$ theo hướng $c^b \to c^u$ (≥ 1) | $\lvert\alpha^u_m\rvert$ theo (43) |
| Bước trong hole | như quét nhưng chỉ đếm ô thuộc H | như quét |
| TRAVERSE | độ dài **Euclid** còn lại của đường Theta\* tới đích | $\lvert\beta - \text{heading}\rvert$ chuẩn hóa về $[0, \pi]$ — dùng `turn_angle()` |
| STAY | 0 | 0 |

### 3.4. `Response` — điều phối trả về, robot PHẢI xử lý đúng

| `ok` | `reason` | `replan` | Robot phải làm |
|---|---|---|---|
| True | None | False | Đã di chuyển: cập nhật `pos`, heading, đường đi riêng. Sau đó (ở lần chạy tiếp) gọi phát hiện cặp tại ô mới |
| False | X1_LOST | False | Không di chuyển. Với bước UNCOVERED: **ô đó chắc chắn đã bị robot thắng phủ** → đo lại $\ell_t$, chọn lại theo ACM. Với TRAVERSE: thử lại cùng ô |
| False | OCCUPIED / CROSSING / LOCKED | False | Không di chuyển. Thử lại **cùng ô** ở bước sau (điều phối tự xử lý nếu kẹt lâu) |
| False | GOAL_TAKEN | True | Đích đã có robot khác nhận. Lập lại đích từ `planning_pairs()` |
| False | GOAL_DEAD | True | Mọi cặp của đích đã bị phủ. Lập lại đích |
| False | OCCUPIED | **True** | Bị robot **hỏng** chặn. Lập lại đường trên `traversable()` (đã loại ô hỏng) |
| False | ABORT | True | Bỏ đường hiện tại. Nếu đang BACKTRACK: đích đã bị nhả. Nếu đang RETURN: coi $q_{resume}$ **đã cạn**. Nếu đang quay lui cục bộ trong hole: **đẩy các cặp cục bộ còn mở vào L chung** (`add_pairs`) rồi rời hole |
| False | YIELDED | True | Robot vừa bị dời bằng `force_step` (vị trí đã đổi). Lập lại mọi thứ từ vị trí mới |

**Quy tắc chung:** `replan=True` ⇒ bỏ **toàn bộ** kế hoạch di chuyển đang dở, tính lại từ `self.pos`, **bất kể** `ok`.

### 3.5. Mười quy tắc bắt buộc với tầng robot (`RobotProtocol`)

1. `run()` là generator. Điều phối gọi `next(gen)` một lần để lấy Intent đầu tiên, sau đó mỗi bước gọi `gen.send(resp)` đúng một lần.
2. Mỗi lần nhận `send`, robot phải `yield` **ngay** Intent cho bước kế tiếp (không được yield hai lần cho một bước).
3. Robot **chỉ đọc** `shared.covered`, `shared.positions`, `shared.planning_pairs(k)`, `shared.traversable()`, `shared.first_pair_at()`, `shared.goal_alive()`. Ghi duy nhất: `shared.add_pairs(k, pairs)`.
4. Khi `ok=True`, **không** tự thêm vào `covered`, **không** tự xóa cặp (điều phối đã làm). Với code Phase 1: thay `moveToCell` bằng hàm chỉ cập nhật `pos` và `path` riêng.
5. Bước UNCOVERED phải là bước **4 hướng** tới ô **chưa phủ**. Bước TRAVERSE tới ô **đã phủ**, kề 8 hướng, bước chéo **không cắt góc** (hai ô cạnh đều đã phủ). Sai → `ContractError`.
6. Đường Theta\* tính trên `shared.traversable()` (= covered trừ ô robot hỏng), rồi **tách từng đoạn thành dãy ô kề nhau**, mỗi bước 1 ô. $L(P)$ và $NT(P)$ vẫn tính theo đỉnh Theta\* (39)–(41), không theo từng ô.
7. Gọi `findBacktrackPairs` **sau** khi bước được chấp nhận (tức ở đầu lần chạy tiếp theo). Như vậy cặp luôn được phát hiện trên bản đồ đã cập nhật của cả đội (cần cho Bổ đề 5.3).
8. Sau bước chéo (quay lui hoặc bị dời), heading **không song song trục**. Trước khi quét tiếp, robot phải đưa heading về một trong 4 hướng trục. ACM tự làm việc này ở `enterBranch`; sau `force_step` thì tầng robot phải tự xử lý.
9. `force_step(cell)`: chỉ cập nhật `pos`, heading, đường đi riêng. **Không yield.** Không phát hiện cặp ở đây.
10. **Không bao giờ** xóa sạch danh sách cặp (dòng `self.L = []` trong `globalBacktrack` của Phase 1 phải bỏ). Không tới được đích nào → yield STAY với `idle=True`.

---

## 4. Dữ liệu chung `shared_state.py`

| Trường | Kiểu | Ai ghi | Ý nghĩa |
|---|---|---|---|
| `t` | int | Điều phối | Bước hiện tại |
| `positions` | {id: Cell} | Điều phối | Vị trí mọi robot (kể cả robot hỏng) |
| `modes` | {id: Mode} | Điều phối (chép từ Intent) | Để thống kê, bộ lọc |
| `covered` | set[Cell] | Điều phối | $C_{cov}(t) = \bigcup_k C^k_{cov}$ (M2). Khởi tạo = các ô xuất phát |
| `covered_by` | {id: set} | Điều phối | Ô do riêng robot k phủ — chỉ để đo |
| `pairs` | list[(c_b, c_u)] | Robot **thêm**, điều phối **xóa** | $\mathcal{L}(t)$ chung, giữ thứ tự xuất hiện |
| `lost_pairs` | set | Điều phối | Cặp không tới được, chỉ ghi lúc dừng |
| `reserved` / `goal_owner` | {id: c_b} / {c_b: id} | Điều phối | Đặt chỗ đích, hai chiều luôn khớp nhau |
| `failed`, `failed_cells` | set | Điều phối | Robot hỏng và ô của chúng |
| `tabu` | {id: {c_b: bước hết hạn}} | Điều phối | Đích robot tạm không được chọn lại |
| `soon_covered` | set | Điều phối | (Mức 2) ô sắp được robot đang quét phủ |

**Các hàm:**

| Hàm | Định nghĩa |
|---|---|
| `add_pairs(k, pairs)` | Thêm cặp nếu: chưa có, chưa nằm trong `lost_pairs`, $c^b$ đã phủ, $c^u$ chưa phủ (giữ (35)) |
| `traversable()` | `covered − failed_cells` |
| `active_pairs()` | `pairs` trừ `lost_pairs` |
| `planning_pairs(k)` | Cặp robot k được chọn làm đích, theo thứ tự: $c^u \notin$ covered; $c^b \notin$ failed_cells; `goal_owner[c_b]` ∈ {không ai, k}; $c^b$ không bị tabu với k; (nếu bật) $c^u \notin$ `soon_covered`. Đây là bản nâng của công thức (5) BoB |
| `goal_alive(c_b)` | Còn ít nhất một cặp hoạt động có $c^b$ đó và $c^u$ chưa phủ |
| `first_pair_at(c_b)` | Cặp **xuất hiện đầu tiên** có $c^b$ đó (quy tắc chọn $c^u$ của ACM §4.5.2) |
| `delete_pairs_with_cu(cell)` | Xóa **mọi** cặp có $c^u$ = cell. Đây là (33)(34) của ACM nâng lên toàn đội (M9) |
| `reserve(k, c_b)` / `release(k)` | Đặt / nhả chỗ. `reserve` tự nhả đích cũ của k |
| `add_tabu(k, c_b, n)` | Cấm k chọn $c^b$ trong n bước |

---

## 5. Vòng lặp một bước `coordinator.py`

### 5.1. Bảy pha của `step()` (khớp 5 bước flowchart ĐX)

```text
step():
  t ← t + 1
  ┌ PHA 1  THU ĐỀ XUẤT  (ĐX Bước 1)
  │   proposed[k] ← Intent robot k đã yield ở lần resume trước (robot đang bị dời: bỏ qua)
  │   intents[k]  ← proposed[k];  robot đang bị dời: intents[k] ← forced_intent(k)
  ├ PHA 2  XUNG ĐỘT ĐÍCH X4 + ĐẶT CHỖ  (ĐX Bước 2-4)      → resolve_goals()   mục 6.3
  │   robot thua → intents[k] đổi thành STAY, response replan
  ├ PHA 3  XUNG ĐỘT DI CHUYỂN X1, X3/X2, X2', KHÓA  (ĐX Bước 2-4) → resolve_moves() mục 6.4
  ├ PHA 4  CẬP NHẬT ĐỒNG THỜI  (ĐX Bước 5)
  │   với mỗi bước được chấp nhận (theo thứ tự id):
  │       positions[k] ← target
  │       nếu UNCOVERED: covered.add, covered_by[k].add, delete_pairs_with_cu(target)   (18)(44)(M9)
  │       nếu forced: robots[k].force_step(target)
  │   tạo response: chấp nhận → OK; từ chối → (False, lý do, replan=False)
  ├ PHA 5  HẬU XỬ LÝ
  │   update_waits() → resolve() chống kẹt (mục 7) → (Mức 2) soon_covered → kiểm tra bất biến
  ├ PHA 6  RESUME  (robot tính đề xuất cho bước sau)
  │   với mỗi robot sống, không đang bị dời, theo thứ tự id:
  │       resp ← pending[k] nếu có (ưu tiên)  ngược lại response pha 4
  │       intent ← gen[k].send(resp);  validate_intent();  lưu
  │   release_locks()
  └ PHA 7  KIỂM TRA DỪNG  (mục 8)
```

### 5.2. Vì sao thứ tự này đúng

| Điểm | Giải thích |
|---|---|
| Ảnh chụp đầu bước tự có | Giữa pha 6 của bước $t$ và pha 4 của bước $t+1$, **không ai** đổi `covered`, `positions`, đặt chỗ. Robot nào resume trước hay sau cũng thấy cùng trạng thái. Hai ngoại lệ: `add_pairs` (thêm cặp không ảnh hưởng tới quyết định di chuyển của robot khác), và `fail_robot` gọi giữa hai bước (vì vậy pha 2 phải kiểm tra lại đích có còn sống / có nằm ở ô hỏng không) |
| Đặt chỗ không thiên vị ID | Robot **không tự đặt chỗ** trong lúc resume, chỉ khai báo `goal`. Điều phối giải X4 ở pha 2 của bước sau, theo ưu tiên. Nếu robot tự đặt chỗ khi resume, robot resume trước luôn thắng |
| Phát hiện cặp sau cập nhật | Pha 6 diễn ra sau pha 4, nên `findBacktrackPairs` của mọi robot thấy ô robot khác vừa phủ (điều kiện của Bổ đề 5.3) |
| Pha 2 trước pha 3 | Robot thua X4 bị đổi thành STAY trước khi xét di chuyển, nên không chiếm ô của ai |
| `pending` ghi đè response | `pending` chỉ được tạo cho robot **bị từ chối** (ABORT, OCCUPIED+replan) hoặc **vừa dời xong** (YIELDED), nên không bao giờ ghi đè một bước đã được chấp nhận |

### 5.3. Hàm khác

| Hàm | Việc |
|---|---|
| `start()` | Tạo generator cho mọi robot, `next()` lấy Intent đầu, kiểm tra hợp đồng |
| `run(fail_at)` | `start()` → lặp `step()` tới khi dừng; `fail_at = {id: bước}` để test bền vững; vượt `max_steps` → `RuntimeError` |
| `fail_robot(k)` | Mục 8.3 |
| `unreachable_pairs()` | BFS (8 hướng, không cắt góc) từ vị trí robot sống trên `traversable()`; trả các cặp mở có $c^b$ không tới được |

---

## 6. Xung đột và ưu tiên `conflict.py`

### 6.1. Hai nhận xét làm bài toán đơn giản

1. **Mọi robot luôn đứng trên ô đã phủ** (ô xuất phát đã phủ; bước UNCOVERED phủ ô mới; bước TRAVERSE đi trên ô đã phủ). Vì vậy **ô chưa phủ không bao giờ có robot đứng**, và:
   - bước UNCOVERED **chỉ** có thể xung đột với bước UNCOVERED khác vào **cùng ô** (X1);
   - bước UNCOVERED không bao giờ xung đột với bước TRAVERSE (đích một bên chưa phủ, một bên đã phủ);
   - robot thua X1 ở bước UNCOVERED: ô đó **chắc chắn** bị robot thắng phủ ngay bước đó → không cần quy tắc "ghi thêm cặp $(c_t, c^F_1)$" của file kế hoạch, vì không có ô nào bị bỏ lại.
2. **Luật bảo thủ "không vào ô đang có robot"** tự bao xung đột đổi chỗ (X2): đổi chỗ nghĩa là cả hai muốn vào ô của nhau, mà cả hai ô đều đang có robot.

### 6.2. Khóa ưu tiên (M8)

```python
move_key(it) = (0 nếu it.forced else 1,  -it.v,  round(it.theta),  it.robot_id)   # nhỏ hơn thắng
goal_key(it) = (-it.v, round(it.theta), it.robot_id)   # goal_rule="paper"  (đúng ĐX)
             = ( it.v, it.robot_id)                    # goal_rule="nearest" (robot gần hơn thắng)
```

- Bước nhường đường (`forced`) luôn đứng đầu.
- $\theta$ làm tròn theo `theta_eps` để tránh sai số dấu phẩy động.
- Kiểm tra ví dụ ĐX: $r_1 = (5, \pi/2, 1)$, $r_2 = (7, \pi, 2)$, $r_3 = (7, \pi/2, 3)$ → thứ tự $r_3, r_2, r_1$ ✓ (có test).

### 6.3. `resolve_goals()` — X4 và đặt chỗ (pha 2)

```text
với mỗi robot k (bỏ qua bước forced):
    g ← intents[k].goal ;  cur ← reserved[k]
    nếu g = None:            nhả cur (robot không còn quay lui)
    nếu g = cur:             nếu không goal_alive(g): nhả, từ chối GOAL_DEAD (replan)
    nếu g mới:
        nếu không goal_alive(g) hoặc g là ô robot hỏng: từ chối GOAL_DEAD
        nếu g đã có robot khác giữ:                     từ chối GOAL_TAKEN
        ngược lại: candidates[g].append(k)
với mỗi g trong candidates:
    sắp xếp theo goal_key → robot đầu được reserve(g); còn lại từ chối GOAL_TAKEN
robot bị từ chối → intents[k] = STAY
```

### 6.4. `resolve_moves()` — X1, X3/X2, X2', khóa (pha 3)

```text
occupied ← {vị trí: id} của MỌI robot (cả robot hỏng) tại thời điểm t
movers   ← robot có kind ≠ STAY, sắp theo move_key
với mỗi k trong movers (từ ưu tiên cao xuống):
    a ← positions[k], b ← target
    nếu k đang bị khóa và b ∈ ô bị khóa (và không forced):  từ chối LOCKED
    nếu b ∈ occupied (của robot khác):                      từ chối OCCUPIED (blocker = robot đó)   # X3, X2
    nếu b đã được robot chấp nhận trước nhận:                từ chối X1_LOST (blocker = robot đó)    # X1
    nếu a→b chéo và cắt một bước chéo đã chấp nhận
        (cùng tâm khối 2×2: a+b = c+d):                       từ chối CROSSING                          # X2'
    ngược lại: chấp nhận, ghi nhận b
```

**Duyệt tham lam theo khóa toàn cục tương đương với "chỉ so ưu tiên trong nhóm xung đột" [ĐX IV.2.a]:** một robot chỉ bị từ chối vì một robot ưu tiên cao hơn **có xung đột với nó**. Robot không xung đột với ai luôn được chấp nhận, bất kể thứ tự.

**Đối chiếu 3 loại xung đột của ĐX:**

| ĐX mục IV.1 | Kiểm tra trong code |
|---|---|
| "Hai robot chung tuyến đường đi tiếp tại $t+1$" | X1 (cùng ô đích) + X2' (hai bước chéo cắt nhau) |
| "Hai robot chung đích khi quay lui" | X4 trong `resolve_goals` |
| "Quỹ đạo giao với vị trí robot khác đang chiếm" | OCCUPIED (bao cả đổi chỗ X2) |

### 6.5. `validate_intent()` — bắt lỗi tích hợp sớm

Gọi mỗi khi nhận Intent. Ném `ContractError` nếu: target không kề 8 hướng; UNCOVERED đi chéo hoặc vào ô đã phủ; TRAVERSE vào ô chưa phủ hoặc bước chéo cắt góc. Lỗi này là **lỗi code tầng robot**, không phải lỗi thuật toán. (Khi test, nó đã bắt được lỗi "dùng heading chéo để quét" ở robot giả lập.)

---

## 7. Chống kẹt `deadlock.py`

### 7.1. Phát hiện

- `wait[k]` tăng 1 mỗi bước robot k bị từ chối **OCCUPIED**; về 0 khi được đi hoặc bị từ chối vì lý do khác. `blocker[k]` = robot đang chiếm ô k muốn vào.
- Xử lý khi `wait[k] ≥ deadlock_K` (mặc định 2), với $j$ = `blocker[k]`, theo thứ tự nấc dưới đây.
- **Chỉ** xử lý khi $j$ hỏng, hoặc $j$ **rảnh** (đề xuất STAY), hoặc **đối đầu** (`blocker[j] = k`). Nếu $j$ đang tự di chuyển thì chờ thêm.

### 7.2. Thang xử lý

| Nấc | Khi nào | Làm gì | Kiểu kẹt nó giải quyết |
|---|---|---|---|
| **R0** | $j$ đã hỏng | Gửi k `(False, OCCUPIED, replan=True)`. k lập lại đường trên `traversable()` (đã loại ô hỏng). Không còn đường → k thành rảnh | Robot hỏng giữa hành lang |
| **R1** | Có ô né | Ứng viên né: chỉ $j$ nếu $j$ rảnh; cả $j$ và k nếu đối đầu. Với mỗi ứng viên $y$ (bên kia là $o$): ô **cấm** = vị trí $o$ ∪ `path` của $o$ ∪ target của $o$; nếu $y$ vốn không đứng trên ô cấm thì bỏ qua ứng viên này; BFS từ $y$ trên `traversable()` trừ vị trí các robot khác, tới ô gần nhất **không bị cấm**. Chọn đường ngắn nhất (hòa: robot rảnh né trước, rồi ID lớn hơn né). Gán `yield_plan[y]`, **khóa** $y$ với $o$ | Đối đầu trong hành lang; robot rảnh đứng giữa đường |
| **R2a** | Không ai né được, $j$ rảnh, k đang giữ đích $g$ | k nhả $g$ (tabu với k), **chuyển** $g$ cho $j$ (`reserve(j, g)`), k nhận ABORT | Hàng robot rảnh chắn kín hành lang dẫn tới đích |
| **R2b** | Còn lại | k nhả đích (tabu), nhận ABORT | Ngõ cụt không có chỗ né |

### 7.3. Thực hiện nhường đường

- Khi robot $y$ có `yield_plan`: điều phối **không resume** generator của $y$; mỗi bước tạo `forced_intent` (TRAVERSE, `forced=True`) tới ô tiếp theo của kế hoạch. Bước forced vẫn qua `resolve_moves` (ưu tiên cao nhất, vẫn phải tôn trọng luật không vào ô có robot).
- Được chấp nhận → `force_step` trên robot, bỏ ô đó khỏi kế hoạch. Bị chặn `deadlock_K` lần liên tiếp → hủy kế hoạch.
- Kế hoạch hết → `pending[y] = (False, YIELDED, replan=True)`, lần resume sau robot lập lại từ vị trí mới.

### 7.4. Khóa nhường đường (bắt buộc — thiếu sẽ livelock)

**Vấn đề tìm được khi test:** robot 2 né sang bên, lập lại đường, rồi **quay lại chiếm đúng ô cũ** trước khi robot 1 đi qua (vì đường của nó dài hơn nên thắng X1). Lặp vô hạn.

**Cách làm:**
- Khi $y$ nhường cho $o$: `locks[y] = (o, t)`.
- Mỗi bước: ô bị khóa với $y$ = `target` ∪ `path` **hiện tại** của $o$ (chỉ khi $o$ đang TRAVERSE). Bước của $y$ vào ô bị khóa → từ chối LOCKED (không tính vào `wait`).
- Mở khóa (`release_locks`, sau pha 6) khi: $o$ không còn TRAVERSE (đã tới nơi, vào nhánh, rảnh), một bên hỏng, hoặc quá `lock_max_steps`.

### 7.5. Tabu

Robot vừa bỏ đích $g$ (R2a, R2b) không được chọn lại $g$ trong `tabu_steps` bước, để không lao lại vào đúng chỗ kẹt. Robot khác vẫn chọn được $g$. Tabu hết hạn tự động.

---

## 8. Điều kiện dừng, cặp mất, robot hỏng

### 8.1. Điều kiện dừng (M14), kiểm tra ở pha 7

```text
dừng ⇔ không robot nào đang bị dời và không còn pending
      ∧ mọi robot SỐNG đều đề xuất idle = True
      ∧ mọi cặp còn mở đều KHÔNG tới được  (thường: không còn cặp mở nào)
```

- Robot WAIT được tính là **rảnh**, nên không có bẫy "hai robot chờ nhau mãi" [BoB §11].
- Nếu mọi robot rảnh mà vẫn còn cặp **tới được** (ví dụ đang bị tabu) → chạy tiếp, tabu sẽ hết hạn.

### 8.2. Cặp mất $\mathcal{L}_{lost}$ — chỉ kết luận lúc dừng

**Lỗi tìm được khi test:** đánh dấu cặp "mất" ngay khi robot hỏng là **sai**. Lúc đó chưa có đường tới $c^b$, nhưng robot khác sau đó phủ thêm ô và **mở lại đường**. Cặp bị bỏ oan → sót ô.

**Quy tắc đúng:** chỉ tính `unreachable_pairs()` khi **mọi robot sống đều rảnh**. Khi đó `covered` không còn tăng, nên "không tới được" là chắc chắn. Ghi vào `lost_pairs` và dừng.

### 8.3. Robot hỏng `fail_robot(k)` (gọi giữa hai bước)

1. `failed.add(k)`, `failed_cells.add(positions[k])`, `modes[k] = FAILED`. Robot vẫn chiếm ô (các robot khác coi là chướng ngại).
2. Nhả đích của k; hủy kế hoạch né, khóa, pending liên quan tới k; đóng generator.
3. Cặp k từng tìm vẫn nằm trong $\mathcal{L}$ chung → robot khác làm tiếp (Định lý 4 BoB).
4. **Không** đánh dấu cặp mất ở đây (mục 8.2).

**Phạm vi bảo đảm:** phủ hết $C'_{acc}$ = ô trống tới được (4 hướng) từ các robot sống, coi ô robot hỏng là vật cản. Đã kiểm chứng bằng test ngẫu nhiên.

---

## 9. Bất biến `invariants.py`

Kiểm tra sau pha 5 mỗi bước khi `check_invariants=True`:

| # | Bất biến | Nguồn |
|---|---|---|
| I1 | Không hai robot cùng một ô | (M13) |
| I2 | Mọi robot đứng trên ô đã phủ | Mục 6.1 |
| I3 | `covered` không giảm | Tăng đơn điệu, dùng trong Định lý 5.4 |
| I4 | `covered` ⊆ ô trống của bản đồ | Đúng nghĩa "phủ" |
| I5 | Mọi cặp hoạt động: $c^b$ đã phủ, $c^u$ chưa phủ, kề 4 hướng | (35) / Bổ đề 5.1 |
| I6 | `reserved` và `goal_owner` khớp nhau, mỗi đích tối đa 1 robot | Đặt chỗ |

Vi phạm → `InvariantError` (lỗi logic, phải dừng sửa ngay).

---

## 10. Cấu hình `config.py`

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `goal_rule` | `"paper"` | X4: `"paper"` = $(-v, \theta, ID)$ đúng ĐX; `"nearest"` = robot gần hơn thắng. Đo trên 300 bản đồ, 4 robot: `nearest` cho makespan tốt hơn khoảng 6% (45,9 so với 48,7 bước). Cả hai đều dừng đúng nhờ R2a |
| `theta_eps` | 1e-9 | Làm tròn $\theta$ khi so |
| `deadlock_K` | 2 | Số bước bị chặn liên tiếp trước khi xử lý kẹt |
| `tabu_steps` | 10 | Thời gian tabu |
| `lock_max_steps` | 60 | Khóa nhường đường tự hết hạn (an toàn) |
| `max_steps` | 100000 | Chặn vòng lặp vô hạn khi test |
| `check_invariants` | True | Tắt khi chạy thực nghiệm lớn để nhanh hơn |
| `filter_near_cover` | False | (Mức 2) Bỏ cặp có $c^u$ nằm trên đoạn thẳng sắp đi của robot đang quét — ví dụ BoB §12.2. Robot COVER cần điền `path` = các ô thẳng phía trước (tối đa $\lfloor\rho\rfloor$) |

---

## 11. Robot giả lập

Để code và test tầng điều phối **trước khi** tầng robot ACM xong:

| File | Hành vi | Dùng để |
|---|---|---|
| `robots/simple_robot.py` | Quét: bước vào ô kề 4 hướng chưa phủ (ưu tiên giữ hướng). Ghi cặp: mọi ô kề 4 hướng trống chưa phủ. Quay lui: BFS trên `traversable()` tới $c^b$ gần nhất trong `planning_pairs`, đi từng ô, vào $c^u$ của `first_pair_at` | Test phủ đầy đủ, X1, X4, robot hỏng |
| `robots/goal_robot.py` | Chỉ đi từ A tới B trên vùng đã phủ; nhận ABORT thì bỏ cuộc | Test đối đầu, nhường đường, khóa, ngõ cụt |

Hai robot này **tuân thủ đúng mười quy tắc ở mục 3.5**, nên cũng là **ví dụ mẫu** cho tầng robot ACM.

---

## 12. Kiểm thử

### 12.1. `tests/test_conflict.py` (đơn vị)

| Test | Kỳ vọng |
|---|---|
| Ví dụ ưu tiên ĐX | Thứ tự $r_3, r_2, r_1$ |
| X1 cùng ô chưa phủ | Robot $v$ lớn hơn vào, robot kia X1_LOST |
| Đổi chỗ trên ô đã phủ | Cả hai OCCUPIED |
| Đi nối đuôi | Robot sau bị OCCUPIED (luật bảo thủ), robot trước đi |
| Hai bước chéo cắt nhau | Một robot CROSSING |
| X4 cùng đích mới, `paper` | Robot $v$ lớn giữ đích, robot kia GOAL_TAKEN + STAY |
| X4, `nearest` | Robot gần giữ đích |
| Đích đã có người giữ / đích chết / robot không còn goal | GOAL_TAKEN / GOAL_DEAD + nhả / nhả đặt chỗ |
| Hai cặp chung $c^b$, một $c^u$ bị phủ | Cặp anh em **vẫn còn** (sửa ĐX IV.3) |
| Intent sai hợp đồng | `ContractError` |

### 12.2. `tests/test_scenarios.py`

| Test | Bản đồ | Kỳ vọng |
|---|---|---|
| Đối đầu trong hành lang | 2 phòng + hành lang 1 ô | Cả hai tới đích, có ≥ 1 lần nhường đường, không livelock |
| Robot rảnh đứng giữa hành lang | Như trên | Robot rảnh bị dời, robot kia qua được |
| Ngõ cụt, robot rảnh đứng trên đích, không có chỗ né | Hành lang cụt | Robot kia bỏ đích (R2b), thuật toán **vẫn dừng** |
| Robot rảnh lùi sâu hơn để nhường | Hành lang cụt dài | Robot rảnh lùi vào trong, robot kia tới đích |
| Robot hỏng giữa hành lang | 2 phòng | R0 kích hoạt, robot kia dừng, không treo |
| 2 robot phủ bản đồ có vật cản | 8×10 | Phủ đúng $C_{acc}$ |

### 12.3. `tests/test_random.py` và `stress.py`

- 1, 2, 3, 4, 6 robot × 2 luật X4 × 60 bản đồ thanh, bật/tắt bộ lọc: `covered == C_acc`.
- 2–4 robot, một robot hỏng ở bước ngẫu nhiên: phủ hết $C'_{acc}$.
- `stress.py`: mê cung hành lang 1 ô (có và không có lỗ thông), bản đồ thanh, 1–8 robot, 40% lần chạy có 1 tới $n-1$ robot hỏng. Kết quả trên 4.800 lần chạy với code cuối: **không lần nào kẹt, sót ô hay va chạm**, tối đa khoảng 410 bước; mọi nhánh xử lý (X1, X2', X3, X4, LOCKED, R0, R1, R2a, R2b, cặp mất) đều được kích hoạt.

---

## 13. Thứ tự code và checklist ghép

### 13.1. Thứ tự viết (mỗi mốc chạy được ngay)

| Mốc | Viết | Kiểm bằng |
|---|---|---|
| M1 | `protocol.py`, `config.py`, `grid_utils.py`, `shared_state.py` | Test cặp: thêm / xóa / planning_pairs |
| M2 | `conflict.py` (ưu tiên, `resolve_moves` chưa có khóa, `resolve_goals`, `validate_intent`) | `test_conflict.py` |
| M3 | `coordinator.py` bản chưa có deadlock + `invariants.py` + `simulator.py` + `simple_robot.py` | Phủ đủ trên bản đồ **thoáng** với 1–4 robot |
| M4 | `deadlock.py`: R0, R1, `goal_robot.py` | Kịch bản đối đầu → **sẽ thấy livelock** |
| M5 | Khóa nhường đường | Kịch bản đối đầu đạt |
| M6 | R2a, R2b, tabu | Ngõ cụt; mê cung nhiều robot |
| M7 | `fail_robot`, điều kiện dừng có cặp mất | Test bền vững |
| M8 | `test_random.py`, `stress.py` | Hàng nghìn lần chạy sạch |
| M9 | Ghép `acm_robot.py` của Phát | Mục 13.2 |

### 13.2. Checklist ghép với tầng robot ACM

- [ ] `acm_robot.py` chạy với **n = 1** cho **đúng** kết quả `ACM_LOS_FINAL.py` (README: 38/38 ô, $L(P) = 41{,}414$, $NT(P) = 18$, 1 lần quay lui toàn cục, 2 hole). Với n = 1, điều phối luôn trả OK, nên mọi khác biệt là lỗi tách bước.
- [ ] Không còn dòng nào gán lại `self.L = ...` hoặc `self.covered = ...`; không còn `self.L = []`.
- [ ] `moveToCell` không tự sửa `covered` và danh sách cặp (hoặc chỉ sửa kiểu không làm gì nếu đã có).
- [ ] `thetaStar` dùng `shared.traversable()`.
- [ ] Đường Theta\* tách thành từng ô; bước chéo không cắt góc.
- [ ] `goal` có mặt trên mọi bước quay lui, kể cả bước vào nhánh.
- [ ] Xử lý đủ 8 dòng của bảng 3.4 (nhất là ABORT trong hole: đẩy cặp cục bộ vào L chung).
- [ ] Heading đưa về trục trước khi quét lại.
- [ ] Không còn `ContractError`, `InvariantError` khi chạy `stress.py` với robot ACM.

---

## 14. Chỗ lệch so với ĐX

| # | ĐX viết | Đặc tả này làm | Lý do | Hỏi cô |
|---|---|---|---|---|
| 1 | "Bộ ba **nhỏ hơn** ưu tiên" nhưng "$v$ **lớn hơn** ưu tiên" | Khóa $(-v, \theta, ID)$, nhỏ hơn thắng | Khớp ví dụ $r_3 > r_2 > r_1$ | Xác nhận |
| 2 | Xóa cặp khi robot **tới $c^b$** hoặc $c^u$ đã phủ | Chỉ xóa khi $c^u$ được phủ | Một $c^b$ có nhiều $c^u$; xóa sớm làm mất nhánh, vi phạm Bổ đề 5.1 | **Có** |
| 3 | $C_{acc} \in \bigcup C^k_{covered}$ | $C_{acc} \subseteq \bigcup C^k_{covered}$ | Ký hiệu tập | Không |
| 4 | X4 so bằng $v$ (robot **xa hơn** thắng) | Giữ làm mặc định, có tùy chọn `nearest` | Stress test: luật ĐX từng gây **livelock** khi robot xa bị kẹt; đã thêm R2a để bảo đảm dừng. `nearest` nhanh hơn ~6% | **Có** |
| 5 | Robot thua "chờ hoặc đề xuất hành động khác" | Chờ 1 bước rồi robot tự đề xuất lại | Đơn giản; với UNCOVERED, ô tranh chấp đã bị phủ nên robot tự chọn hướng khác | Xác nhận |
| 6 | Chưa có deadlock (mục IV.4) | R0, R1 + khóa, R2a, R2b | Khoảng trống ĐX nêu — **đóng góp của nhóm** | Báo cáo |
| 7 | Không nói thời gian | 1 bước = 1 ô; quay không tốn bước | Cần thống nhất để đo makespan | **Có** |

---

## 15. Hạn chế đã biết

1. **Chưa có chứng minh hình thức** rằng thang R0–R2b luôn thoát kẹt. Bằng chứng hiện có là thực nghiệm (4.800 lần chạy, gồm các mê cung đông robot nhất). Hướng chứng minh: hàm tiềm năng $|C_{cov}|$ kết hợp số đích được chuyền lên trước (R2a).
2. **Luật bảo thủ** làm robot đi nối đuôi cách 1 ô, tốn thêm bước trong hành lang đông. Có thể nới thành "cho phép vào ô robot khác đang rời" (phải xét chuỗi phụ thuộc) ở Mức 2.
3. **Robot hỏng chắn lối duy nhất** vào một vùng: vùng đó không thể phủ (bất kỳ thuật toán nào). Thuật toán vẫn dừng và báo cặp mất.
4. **Bộ điều phối trung tâm** là điểm lỗi duy nhất; tính bền vững chỉ áp dụng cho robot hỏng.
5. **Truyền thông hoàn hảo, đồng bộ** như giả thiết của ĐX và BoB.
6. Hiệu năng: BFS chọn ô né và kiểm tra cặp mất là $O(|C_{cov}|)$ mỗi lần gọi, đủ cho lưới tới khoảng 50×50.
