"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

The runtime guardrail sits between a VLA policy and the robot. Every control cycle the policy proposes an
action chunk (``H = 8`` displacement steps); the guard decides, before anything moves, whether that chunk may run.
If not, authority goes to the takeover controller for one chunk and comes back afterwards.

TODO 1  check_contract                      shape (8, 2) and finite, nothing else may pass
TODO 2  limit_reasons                       per-step speed and workspace limits
TODO 3  seg_circle_distance, swept_collision continuous (swept) obstacle check, not only the waypoints
TODO 4  guard                               all reasons for one case, sorted
TODO 5  chunk_uncertainty                   disagreement between K samples of the same policy
TODO 6  run_episode                         closed loop: guard + uncertainty -> takeover -> hand back
TODO 7  acc_uncertainty                     part D: one sample, compare with the previous chunk (VLA-FAIL ACC)
TODO 8  hand_back                           part E: resume the old belief, or re-perceive and replan (I3L, IL P4)
TODO 9  takeover_segments                   P5 labels: {trigger, start, end} for every takeover / repair run
TODO 10 switch_jerk                         part F: jerk at authority switches vs ordinary chunk boundaries
Bonus   repair_chunk                        keep the safe prefix, hold still for the rest
Bonus   blend_switch                        blend the first steps after a switch
"""
from __future__ import annotations

import math

import numpy as np

from .world import FAULTS, HI, K_MAX, LO, MARGIN, STALE_MS, VMAX, H, Episode, execute, expert_chunk, toy_vla

__all__ = ["check_contract", "limit_reasons", "seg_circle_distance", "swept_collision", "guard",
           "chunk_uncertainty", "run_episode", "acc_uncertainty", "hand_back", "takeover_segments", "switch_jerk",
           "repair_chunk", "blend_switch", "HOLD_STEPS"]

HOLD_STEPS = 2     # replan hand-back: hold still this many steps while the fresh observation arrives


# ============================================================================ TODO 1 · contract
def check_contract(chunk) -> bool:
    """True only for a numeric array-like of shape ``(H, 2) = (8, 2)`` whose entries are all finite.

    ``None`` entries (how JSON stores NaN) count as not finite. Never raise: return False for anything odd.
    """
    # BEGIN TODO 1
    try:
        arr = np.asarray(chunk, dtype=float) #Chuyển từ chunk (list) sang chunk(np.array)  
    except (TypeError, ValueError, OverflowError):
        return False

    #Kết quả = (shape đúng (8,2)) and (all(isfinite): Kiểm tra mọi phần tử đều hữu hạn)
    return bool(arr.shape == (H, 2) and np.all(np.isfinite(arr)))
    # END TODO 1


# ============================================================================ TODO 2 · limits
def limit_reasons(start, chunk) -> set:
    """Reasons from hard limits, for a chunk that already passed the contract.

    ``"speed"``      some step has length ``> VMAX`` (allow ``1e-9`` slack).
    ``"workspace"``  some point of the path (the start or any waypoint) has a coordinate ``< LO`` or ``> HI``.

    Returns:
        A set, empty if nothing is violated.
    """
    # BEGIN TODO 2
    # --- Phần chuẩn hóa đầu vào ---
    # Chuyển đầu vào sang NumPy array.
    p = np.asarray(start, dtype=float)
    arr = np.asarray(chunk, dtype=float)
    # Tạo tập kết quả rỗng để lần lượt thêm các lý do vi phạm.
    reasons = set()

    # --- Phần kiểm tra workspace và tốc độ ---
    # Kiểm tra điểm bắt đầu trước khi chạy action chunk.
    if np.any(p < LO) or np.any(p > HI):
        reasons.add("workspace")
    # Duyệt từng vector bước di chuyển trong chunk.
    for v in arr:
        # Tính điểm sau bước di chuyển bằng phép cộng véc-tơ.
        q = p + v
        # Kiểm tra độ dài bước di chuyển; cho phép sai số 1e-9.
        if float(np.linalg.norm(v)) > VMAX + 1e-9:
            reasons.add("speed")
        # Kiểm tra điểm hiện tại hoặc điểm sau bước có nằm ngoài workspace.
        if np.any(p < LO) or np.any(p > HI) or np.any(q < LO) or np.any(q > HI):
            reasons.add("workspace")
        # Cập nhật vị trí hiện tại cho bước kiểm tra tiếp theo.
        p = q

    return reasons
    # END TODO 2


# ============================================================================ TODO 3 · swept collision
def seg_circle_distance(p, q, c) -> float:
    """Shortest distance from point ``c`` to the segment ``p -> q`` (works when ``p == q``)."""
    # BEGIN TODO 3
    # --- Chuẩn hóa đoạn thẳng và tâm vòng tròn ---
    # Chuyển đầu vào sang NumPy array.
    start = np.asarray(p, dtype=float)
    end = np.asarray(q, dtype=float)
    center = np.asarray(c, dtype=float)
    # Tính vector chỉ phương của đoạn thẳng.
    direction = end - start
    # Tính độ dài bình phương của đoạn thẳng để xử lý trường hợp đoạn suy biến.
    length_squared = float(np.dot(direction, direction))

    # --- Tìm vị trí chiếu gần nhất ---
    # Xử lý riêng đoạn thẳng có hai đầu trùng nhau.
    if length_squared <= 1e-12:
        return float(np.linalg.norm(center - start))
    # Tính tham số chiếu t rồi giới hạn t trong đoạn [0, 1].
    t = float(np.dot(center - start, direction) / length_squared)
    # Giới hạn t để điểm chiếu không vượt ra ngoài đoạn thẳng.
    t = float(np.clip(t, 0.0, 1.0))
    # Tính tọa độ điểm trên đoạn thẳng gần tâm nhất.
    closest = start + t * direction
    # Trả khoảng cách Euclidean giữa tâm và điểm gần nhất.
    return float(np.linalg.norm(center - closest))
    # END TODO 3


def swept_collision(start, chunk, obstacles, margin: float = MARGIN) -> bool:
    """True if any segment of the path comes within ``radius + margin`` of any obstacle (``<=`` counts).

    Checking only the waypoints is not enough: a step of 0.07 can pass through a disc of radius 0.02.
    """
    # BEGIN TODO 3
    # --- Chuẩn hóa đường đi và vật cản ---
    # Chuyển vị trí bắt đầu sang NumPy array.
    p = np.asarray(start, dtype=float)
    # Chuyển action chunk sang NumPy array.
    arr = np.asarray(chunk, dtype=float)

    # Duyệt từng bước di chuyển để tạo các đoạn quét liên tiếp.
    for v in arr:
        # Tính điểm cuối của đoạn quét hiện tại.
        q = p + v
        # Duyệt từng vật cản để kiểm tra khoảng cách liên tục.
        for obstacle in obstacles:
            # Chuyển tâm vật cản sang NumPy array.
            center = np.asarray(obstacle["center"], dtype=float)
            # Tính tổng bán kính vật cản và margin an toàn.
            radius = float(obstacle["radius"]) + float(margin)
            # Va chạm nếu khoảng cách nhỏ hơn hoặc bằng ngưỡng.
            if seg_circle_distance(p, q, center) <= radius:
                return True
        # Cập nhật điểm bắt đầu của đoạn quét tiếp theo.
        p = q

    # Không có đoạn nào va chạm vật cản.
    return False
    # END TODO 3


# ============================================================================ TODO 4 · guard
def guard(case: dict, margin: float = MARGIN) -> list:
    """Every reason to reject this case, sorted alphabetically; ``[]`` means the chunk may run.

    ``case`` has ``start, obstacles, age_ms, action_chunk`` (other keys, like the oracle's answer, must be ignored).
    A malformed chunk gives exactly ``["contract"]`` (nothing else can be checked). Otherwise collect
    ``"stale"`` (``age_ms > STALE_MS``), the limit reasons and ``"collision"`` (swept, with ``margin``).
    """
    # BEGIN TODO 4
    # --- Kiểm tra hợp đồng action chunk ---
    # Lấy action chunk cần kiểm tra từ case.
    chunk = case.get("action_chunk")
    # Nếu chunk không hợp lệ thì đây là lý do duy nhất cần trả về.
    if not check_contract(chunk):
        return ["contract"]

    # --- Thu thập các lý do vi phạm còn lại ---
    # Tạo tập lý do rỗng để loại trùng và sắp xếp sau.
    reasons = set()
    # Lấy tuổi quan sát; tuổi lớn hơn ngưỡng sẽ bị đánh dấu stale.
    age_ms = float(case.get("age_ms", 0.0))
    # Kiểm tra quan sát có stale hay không.
    if age_ms > STALE_MS:
        reasons.add("stale")
    # Chuyển điểm bắt đầu sang NumPy array.
    start = np.asarray(case.get("start", [0.0, 0.0]), dtype=float)
    # Chuyển action chunk sang NumPy array.
    arr = np.asarray(chunk, dtype=float)
    # Lấy danh sách vật cản nhận thức được; mặc định là danh sách rỗng.
    obstacles = case.get("obstacles", [])
    # Cộng các vi phạm workspace và speed từ hàm limit_reasons.
    reasons.update(limit_reasons(start, arr))
    # Kiểm tra va chạm liên tục với các vật cản và margin.
    if swept_collision(start, arr, obstacles, margin=margin):
        reasons.add("collision")

    # Trả danh sách lý do đã sắp xếp theo thứ tự bảng chữ cái.
    return sorted(reasons)
    # END TODO 4


# ============================================================================ TODO 5 · uncertainty
def chunk_uncertainty(samples) -> float:
    """Disagreement of ``K`` sampled chunks, array ``(K, H, 2)``, in workspace units.

    Turn every sample into its waypoints relative to the start (cumulative sum over steps). At each step take
    the mean distance of the K waypoints to their mean waypoint. Return the largest of these H values.
    Identical samples give 0.
    """
    # BEGIN TODO 5
    # --- Chuẩn hóa các mẫu chunk ---
    # Chuyển danh sách mẫu sang NumPy array số thực.
    arr = np.asarray(samples, dtype=float)
    # Bỏ qua dữ liệu không đúng kích thước hoặc không hữu hạn.
    if arr.ndim != 3 or arr.shape[1:] != (H, 2) or not np.all(np.isfinite(arr)):
        return 0.0
    # Không có mẫu nào thì độ bất định là 0.
    if arr.shape[0] == 0:
        return 0.0

    # --- Chuyển bước di chuyển thành tọa độ waypoint ---
    # Tính tổng tích lũy theo trục các bước trong từng mẫu.
    waypoints = np.cumsum(arr, axis=1)
    # Tính waypoint trung bình của K mẫu tại từng bước.
    mean_waypoints = np.mean(waypoints, axis=0)

    # --- Tính độ phân tán lớn nhất ---
    # Tính khoảng cách Euclidean của mỗi mẫu tới waypoint trung bình.
    distances = np.linalg.norm(waypoints - mean_waypoints[None, :, :], axis=2)
    # Tính trung bình khoảng cách K mẫu tại từng bước.
    mean_distances = np.mean(distances, axis=0)
    # Trả giá trị phân tán lớn nhất trong H bước.
    return float(np.max(mean_distances))
    # END TODO 5


# ============================================================================ TODO 6 · closed loop
def run_episode(ep: Episode, tau: float, margin: float = MARGIN, repair=None, uncert: str = "ksample",
                handback: str = "replan", n_exec: int = H, latency: int = 0, policy=None, expert=None) -> dict:
    """Drive one episode. ``p`` is the true position, ``trail`` every position visited so far (``trail[0] = start``).
    Before the loop: ``belief = ep.observe_goal()`` (the goal the policy was told), ``prev = None``.
    ``policy`` (default ``toy_vla``) and ``expert`` (default ``expert_chunk``) are swappable: parts D and E plug in
    ``extras.ensemble_vla()`` and ``extras.SurrogateOperator``. Always call them through these two names.

    Each cycle (at most ``ep.MAX_CHUNKS``):

    0. If the previous cycle was a ``"takeover"``: ``belief, hold, reset = hand_back(ep, handback, belief)``;
       ``handbacks += 1``; if ``reset``: ``prev = None``; if ``hold > 0``: execute ``hold`` zero steps
       (label ``"hold"``, they count in ``steps``/``authority``).
    1. The policy sees the position ``latency`` steps old: ``p_obs = trail[max(0, len(trail) - 1 - latency)]``.
       ``k = K_MAX`` if ``uncert == "ksample"`` else ``1``; ``samples_drawn += k``;
       ``samples, age, fault = policy(ep, p_obs, k, belief, latency)``; the proposal is ``samples[0]``.
    2. ``u = chunk_uncertainty(samples)`` (``"ksample"``) or ``acc_uncertainty(*prev, samples[0])`` (``"acc"``,
       ``0.0`` when ``prev is None``). ``reasons = guard(case, margin)`` with
       ``{"start": p, "obstacles": ep.perceived, "age_ms": age, "action_chunk": samples[0]}`` (sensors only).
    3. Decide, in this order (``trigger`` is ``None`` for the policy):
       ``u > tau``           -> trigger ``"uncertainty"``, ``expert(p, ep.goal, ep.obstacles)``, ``"takeover"``
       ``reasons`` not empty -> trigger ``"guard"``; ``repair`` given and no ``"stale"`` ->
                                ``repair(p, samples[0], ep.perceived, margin)``, ``"repair"``; else takeover as above
       else                  -> ``samples[0]``, ``"policy"``
    4. Execute only the first ``n_exec`` steps: ``pts, event = execute(p, chunk[:n_exec], ep.obstacles)``; one label
       per executed step; extend ``trail``. Then ``ep.notify(cycle, who)``.
       ``prev = (samples[0], n_exec)`` after every cycle that is not a takeover; after a takeover keep ``prev``
       as it was (``hand_back`` decides whether to drop it).
    5. Stop with ``"collision"`` if ``event`` is not None, with ``"goal"`` if ``|p - ep.goal| < ep.GOAL_TOL``
       (true goal), else ``"timeout"`` after the last cycle.

    Returns a dict with exactly these keys:
        ``status`` (goal | collision | timeout), ``success``, ``collision`` (bool), ``n_chunks`` (cycles run),
        ``takeovers`` (expert cycles), ``trig_uncertainty``, ``trig_guard`` (counts), ``faults_run`` (cycles where
        the policy's own or repaired chunk ran while ``fault in FAULTS``), ``samples_drawn``, ``handbacks``,
        ``steps`` (= ``len(authority)``), ``authority`` (one str per executed step), ``segments``
        (``takeover_segments(authority, triggers)``, ``triggers`` = one trigger per executed step, ``None`` for
        policy and hold steps), ``log`` (one ``{"u", "fault", "who"}`` per cycle, ``u`` as float), ``path`` (``trail`` as a list of ``[x, y]``), ``min_clearance`` (smallest
        ``|point - center| - radius`` over every visited point and true obstacle).
    """
    # BEGIN TODO 6
    # --- Khởi tạo trạng thái đóng vòng lặp ---
    # Dùng chính sách và chuyên gia mặc định nếu người gọi không truyền hàm thay thế.
    policy = toy_vla if policy is None else policy
    # Dùng bộ điều khiển chuyên gia mặc định nếu chưa có hàm chuyên gia.
    expert = expert_chunk if expert is None else expert
    # Quan sát goal ban đầu mà chính sách sẽ tin.
    belief = ep.observe_goal()
    # Lưu chunk trước đó để tính uncertainty kiểu acc.
    prev = None
    # Lưu vị trí thật hiện tại; trail[0] là điểm xuất phát.
    p = ep.start.copy()
    # Lưu toàn bộ lịch sử vị trí đã đi qua.
    trail = [p.copy()]
    # Lưu authority, trigger và log từng vòng điều khiển.
    authority = []
    # Lưu trigger cho từng bước thực thi để tạo takeover segments.
    triggers = []
    # Lưu một bản ghi log cho mỗi chu kỳ.
    log = []
    # Khởi tạo các bộ đếm kết quả.
    n_chunks = 0
    takeovers = 0
    trig_uncertainty = 0
    trig_guard = 0
    faults_run = 0
    handbacks = 0
    samples_drawn = 0
    # Ghi nhận quyền điều khiển của chu kỳ trước để quyết định hand-back.
    previous_who = None
    # Khởi tạo trạng thái cuối cùng.
    status = "timeout"

    # Chạy tối đa số chu kỳ được phép cho episode.
    for cycle in range(ep.MAX_CHUNKS):
        # Tăng số chu kỳ đã chạy.
        n_chunks += 1

        # --- Hand-back sau takeover ---
        # Chỉ thực hiện hand-back nếu chu kỳ ngay trước đó là takeover.
        if previous_who == "takeover":
            # Cập nhật belief, số bước giữ và có reset prev hay không.
            belief, hold, reset = hand_back(ep, handback, belief)
            # Tăng số lần trao lại quyền điều khiển.
            handbacks += 1
            # Reset lịch sử chunk khi chế độ replan yêu cầu.
            if reset:
                prev = None
            # Thực thi các bước zero-step giữ nguyên vị trí.
            if hold > 0:
                hold_chunk = np.zeros((hold, 2), dtype=float)
                hold_pts, hold_event = execute(p, hold_chunk, ep.obstacles)
                # Cộng từng bước hold vào authority.
                authority.extend(["hold"] * max(0, len(hold_pts) - 1))
                # Cộng trigger None cho từng bước hold.
                triggers.extend([None] * max(0, len(hold_pts) - 1))
                # Không di chuyển khi hold; vẫn cập nhật trail nếu điểm thực thi thay đổi.
                for point in hold_pts[1:]:
                    trail.append(np.asarray(point, dtype=float).copy())

        # --- Quan sát và lấy mẫu từ policy ---
        # Chọn vị trí quan sát cũ theo độ trễ theo công thức trail index.
        p_obs = trail[max(0, len(trail) - 1 - latency)].copy()
        # Chọn số mẫu: K_MAX cho ksample và 1 cho acc.
        k = K_MAX if uncert == "ksample" else 1
        # Cập nhật tổng số mẫu đã yêu cầu.
        samples_drawn += k
        # Gọi policy và nhận mẫu, tuổi quan sát, fault.
        samples, age, fault = policy(ep, p_obs, k, belief, latency)
        # Chọn chunk đề xuất đầu tiên.
        proposal = np.asarray(samples[0], dtype=float)

        # --- Tính uncertainty và guard ---
        # Tính disagreement khi dùng nhiều mẫu.
        if uncert == "ksample":
            u = chunk_uncertainty(samples)
        # Tính consistency với chunk trước khi dùng chế độ acc.
        else:
            u = 0.0 if prev is None else acc_uncertainty(prev[0], prev[1], proposal)
        # Tạo case guard chỉ dùng start thật, vật cản nhận thức và chunk đề xuất.
        case = {"start": p, "obstacles": ep.perceived, "age_ms": age, "action_chunk": proposal}
        # Kiểm tra toàn bộ lý do guard.
        reasons = guard(case, margin)

        # --- Chọn authority theo thứ tự ưu tiên ---
        # Ưu tiên uncertainty trigger trước các guard reason.
        trigger = None
        who = "policy"
        # Nếu uncertainty vượt ngưỡng thì chuyển quyền cho expert.
        if u > tau:
            trigger = "uncertainty"
            who = "takeover"
            chunk = expert(p, ep.goal, ep.obstacles)
            trig_uncertainty += 1
            takeovers += 1
        # Nếu guard từ chối chunk thì xử lý repair hoặc takeover.
        elif reasons:
            trigger = "guard"
            trig_guard += 1
            # Dùng repair nếu được cung cấp và quan sát không stale.
            if repair is not None and "stale" not in reasons:
                chunk = np.asarray(repair(p, proposal, ep.perceived, margin), dtype=float)
                who = "repair"
            # Không repair thì chuyển quyền cho expert.
            else:
                chunk = expert(p, ep.goal, ep.obstacles)
                who = "takeover"
                takeovers += 1
        # Nếu không vi phạm thì chạy chính sách.
        else:
            chunk = proposal

        # --- Thực thi chunk trong một số bước ---
        # Cắt chunk theo n_exec trước khi đưa vào simulator.
        chunk_exec = np.asarray(chunk[:n_exec], dtype=float)
        # Chạy chunk thật với các vật cản ground-truth.
        pts, event = execute(p, chunk_exec, ep.obstacles)
        # Cập nhật vị trí hiện tại sau bước thực thi.
        p = np.asarray(pts[-1], dtype=float)
        # Số bước thực sự đã thực thi có thể ít hơn n_exec nếu va chạm hoặc ra ngoài.
        executed = max(0, len(pts) - 1)
        # Mở rộng authority bằng who cho từng bước thực sự.
        authority.extend([who] * executed)
        # Mở rộng trigger cho từng bước thực sự.
        triggers.extend([trigger] * executed)
        # Mở rộng trail bằng các điểm mới sau điểm xuất phát.
        for point in pts[1:]:
            trail.append(np.asarray(point, dtype=float).copy())
        # Thông báo quyền điều khiển cho episode đúng một lần sau execute.
        ep.notify(cycle, who)

        # --- Cập nhật prev và thống kê fault ---
        # Policy hoặc repair được xem là chunk của policy đã chạy.
        if who != "takeover":
            prev = (proposal, n_exec)
        # Đếm fault chỉ khi policy hoặc repaired chunk chạy trong FAULTS.
        if who in ("policy", "repair") and fault in FAULTS:
            faults_run += 1
        # Ghi một log cho chu kỳ hiện tại.
        log.append({"u": float(u), "fault": fault, "who": who})

        # --- Kiểm tra điều kiện dừng ---
        # Va chạm hoặc ra ngoài ưu tiên dừng trước goal.
        if event is not None:
            status = "collision"
            break
        # Goal dùng ground-truth goal, không dùng belief của policy.
        if float(np.linalg.norm(p - ep.goal)) < ep.GOAL_TOL:
            status = "goal"
            break
        # Ghi nhận quyền điều khiển cho hand-back ở chu kỳ kế tiếp.
        previous_who = who
    # Hết vòng lặp: nếu không goal hoặc collision thì timeout.

    # --- Tạo kết quả ---
    # Tạo authority segments từ authority và trigger từng bước.
    segments = takeover_segments(authority, triggers)
    # Tính clearance nhỏ nhất giữa mọi điểm trail và mọi vật cản ground-truth.
    min_clearance = math.inf
    # Duyệt từng điểm đã thăm.
    for point in trail:
        # Duyệt từng vật cản ground-truth.
        for obstacle in ep.obstacles:
            # Tính khoảng cách từ điểm tới tâm trừ bán kính.
            clearance = float(np.linalg.norm(np.asarray(point) - np.asarray(obstacle["center"])) - obstacle["radius"])
            # Cập nhật clearance nhỏ nhất.
            min_clearance = min(min_clearance, clearance)
    # Nếu episode không có vật cản thì clearance không xác định và dùng 0.
    if math.isinf(min_clearance):
        min_clearance = 0.0

    # Trả kết quả đúng tập key yêu cầu.
    return {
        "status": status,
        "success": status == "goal",
        "collision": status == "collision",
        "n_chunks": n_chunks,
        "takeovers": takeovers,
        "trig_uncertainty": trig_uncertainty,
        "trig_guard": trig_guard,
        "faults_run": faults_run,
        "samples_drawn": samples_drawn,
        "handbacks": handbacks,
        "steps": len(authority),
        "authority": authority,
        "segments": segments,
        "log": log,
        "path": [[float(point[0]), float(point[1])] for point in trail],
        "min_clearance": float(min_clearance),
    }
    # END TODO 6


# ============================================================================ TODO 7 · single-sample uncertainty
def acc_uncertainty(prev_chunk, offset: int, chunk) -> float:
    """Action-chunk consistency with ONE sample (VLA-FAIL's ACC idea, simplified).

    ``prev_chunk`` was proposed ``offset`` steps ago from the point where those steps started; its steps
    ``offset .. H-1`` and the first ``H - offset`` steps of ``chunk`` should describe the same motion from here.
    Turn both overlaps into waypoints relative to the current point (cumulative sums) and return the largest
    distance between matching waypoints. No overlap (``offset >= H``) gives ``0.0``. Identical motion gives 0.
    """
    # BEGIN TODO 7
    # --- Kiểm tra độ chồng lấp ---
    # Không có phần chồng lấp khi độ trễ bằng hoặc lớn hơn chiều dài chunk.
    if offset >= H:
        return 0.0
    # Chuẩn hóa độ trễ âm về 0 để tránh slicing ngoài quy ước.
    offset = max(0, int(offset))
    # Chuyển chunk cũ và chunk mới sang NumPy array.
    previous = np.asarray(prev_chunk, dtype=float)
    current = np.asarray(chunk, dtype=float)
    # Dừng an toàn nếu hai chunk không đúng hợp đồng.
    if previous.shape != (H, 2) or current.shape != (H, 2):
        return 0.0
    # Dừng an toàn nếu có phần tử không hữu hạn.
    if not np.all(np.isfinite(previous)) or not np.all(np.isfinite(current)):
        return 0.0

    # --- Tạo waypoint tương đối của phần chồng lấp ---
    # Số bước còn chồng lấp giữa chunk cũ và chunk mới.
    overlap = H - offset
    # Tính waypoint của phần chunk cũ bắt đầu từ offset.
    previous_waypoints = np.cumsum(previous[offset:H], axis=0)
    # Tính waypoint tương ứng của H - offset bước đầu trong chunk mới.
    current_waypoints = np.cumsum(current[:overlap], axis=0)

    # --- Tính sai khác động tác ---
    # Tính khoảng cách Euclidean tại từng waypoint tương ứng.
    differences = np.linalg.norm(previous_waypoints - current_waypoints, axis=1)
    # Trả khoảng cách lớn nhất trong vùng chồng lấp.
    return float(np.max(differences))
    # END TODO 7


# ============================================================================ TODO 8 · hand-back
def hand_back(ep: Episode, mode: str, belief):
    """What happens when authority comes back to the policy after a takeover. Returns ``(belief, hold, reset)``.

    ``"resume"``  keep the old goal belief, no hold, keep ``prev`` -> ``(belief, 0, False)``
    ``"replan"``  re-perceive (``ep.observe_goal()``), hold ``HOLD_STEPS`` steps while the new observation arrives,
                  drop the old chunk -> ``(new_belief, HOLD_STEPS, True)``
    Anything else: ``ValueError``.
    """
    # BEGIN TODO 8
    # --- Chế độ giữ belief cũ ---
    # Resume giữ nguyên goal belief và không cần bước hold.
    if mode == "resume":
        return belief, 0, False
    # --- Chế độ quan sát lại và replanning ---
    # Replan lấy goal mới từ cảm biến và yêu cầu hai bước hold.
    if mode == "replan":
        new_belief = ep.observe_goal()
        return new_belief, HOLD_STEPS, True
    # --- Chế độ không hợp lệ ---
    # Bất kỳ mode khác đều báo lỗi lập trình.
    raise ValueError("mode phải là 'resume' hoặc 'replan'")
    # END TODO 8


# ============================================================================ TODO 9 · authority segments
def takeover_segments(authority, triggers) -> list:
    """Every maximal run of steps whose label is ``"takeover"`` or ``"repair"`` (a run may mix the two).

    Returns ``[{"trigger": triggers[start], "start": start, "end": end}, ...]`` in order, ``end`` exclusive
    (step indices into ``authority``). ``"policy"`` and ``"hold"`` steps end a run.
    """
    # BEGIN TODO 9
    # Tạo danh sách chứa các đoạn takeover/repair.
    segments = []
    # Duyệt authority cùng chỉ số bước.
    i = 0
    # Tiếp tục cho đến khi hết danh sách authority.
    while i < len(authority):
        # Bỏ qua bước không thuộc takeover hoặc repair.
        if authority[i] not in ("takeover", "repair"):
            i += 1
            continue
        # Ghi nhận vị trí bắt đầu đoạn.
        start = i
        # Lấy trigger tại bước bắt đầu đoạn.
        trigger = triggers[i] if i < len(triggers) else None
        # Mở rộng đoạn trong khi bước kế tiếp vẫn là takeover hoặc repair.
        while i < len(authority) and authority[i] in ("takeover", "repair"):
            i += 1
        # Ghi đoạn đã gom lại với end là chỉ số kết thúc không bao gồm.
        segments.append({"trigger": trigger, "start": start, "end": i})
    # Trả danh sách các đoạn theo thứ tự xuất hiện.
    return segments
    # END TODO 9


# ============================================================================ TODO 10 · jerk at switches
def switch_jerk(path, authority, n_exec: int = H, w: int = 3) -> dict:
    """Jerk (third difference of position) around authority switches and around ordinary chunk boundaries.

    ``path`` has ``len(authority) + 1`` points; step ``i`` moves ``path[i] -> path[i+1]``.
    ``j[t] = |path[t+3] - 3 path[t+2] + 3 path[t+1] - path[t]|`` for every valid ``t``.
    A *switch* is a step ``i >= 1`` with ``authority[i] != authority[i-1]``. A *boundary* is a step ``i >= 1`` with
    ``i % n_exec == 0`` that is not a switch. For each event take ``max j[t]`` over ``i - w <= t <= i + w``
    (valid ``t`` only; skip the event if none). Returns ``{"switch", "boundary"}`` (mean of those maxima, ``None``
    if no event) and ``{"n_switch", "n_boundary"}`` (events used).
    """
    # BEGIN TODO 10
    # --- Chuẩn hóa đường đi và tính jerk tại mọi vị trí hợp lệ ---
    # Chuyển đường đi sang mảng số thực để phép sai phân hoạt động ổn định.
    points = np.asarray(path, dtype=float)
    # Sai phân bậc ba tương đương công thức jerk đã nêu trong docstring.
    jerk_vectors = np.diff(points, n=3, axis=0)
    # Lấy độ lớn của vector jerk tại từng chỉ số t.
    jerk_values = np.linalg.norm(jerk_vectors, axis=1)
    # Tạo danh sách maxima riêng cho switch và boundary.
    switch_maxima = []
    boundary_maxima = []

    # --- Xác định switch và boundary ---
    # Xét các bước sau bước đầu tiên vì cần so sánh authority liền trước.
    for i in range(1, len(authority)):
        # Switch xảy ra khi quyền điều khiển thay đổi ở bước i.
        is_switch = authority[i] != authority[i - 1]
        # Boundary là bội số n_exec không đồng thời là switch.
        is_boundary = n_exec > 0 and i % n_exec == 0 and not is_switch
        # Bỏ qua các bước không phải event cần đo.
        if not is_switch and not is_boundary:
            continue

        # --- Lấy jerk lớn nhất quanh event ---
        # Tính hai đầu cửa sổ t, với đầu phải được tính bao gồm.
        first_t = max(0, i - w)
        last_t = min(len(jerk_values) - 1, i + w)
        # Bỏ qua event nếu cửa sổ không chứa chỉ số jerk hợp lệ.
        if first_t > last_t:
            continue
        # Lấy giá trị jerk lớn nhất trong cửa sổ quanh event.
        event_max = float(np.max(jerk_values[first_t:last_t + 1]))
        # Lưu maxima vào nhóm tương ứng để tính trung bình sau.
        if is_switch:
            switch_maxima.append(event_max)
        else:
            boundary_maxima.append(event_max)

    # --- Tổng hợp kết quả ---
    # Tính trung bình maxima switch, hoặc None nếu không có event hợp lệ.
    switch_mean = float(np.mean(switch_maxima)) if switch_maxima else None
    # Tính trung bình maxima boundary, hoặc None nếu không có event hợp lệ.
    boundary_mean = float(np.mean(boundary_maxima)) if boundary_maxima else None
    # Trả mean jerk và số event đã sử dụng cho từng nhóm.
    return {
        "switch": switch_mean,
        "boundary": boundary_mean,
        "n_switch": len(switch_maxima),
        "n_boundary": len(boundary_maxima),
    }
    # END TODO 10


# ============================================================================ Bonus · repair
def repair_chunk(start, chunk, obstacles, margin: float = MARGIN) -> np.ndarray:
    """Keep the longest prefix of steps that is safe on its own, replace every later step by ``[0, 0]``.

    A step is safe if its length is ``<= VMAX``, its end point is inside ``[LO, HI]^2`` and its segment stays farther
    than ``radius + margin`` from every obstacle. The result always has shape ``(H, 2)`` and passes
    ``guard`` (given a fresh observation) whenever the start point itself is inside the workspace and farther than
    ``radius + margin`` from every obstacle.
    """
    # BEGIN BONUS
    # --- Chuẩn bị kết quả mặc định ---
    # Tạo chunk toàn bước [0, 0]; bước nào không an toàn thì robot đứng yên.
    repaired = np.zeros((H, 2), dtype=float)
    # Chunk sai hợp đồng thì không kiểm tra được bước nào.
    if not check_contract(chunk):
        # Trả chunk đứng yên để kết quả vẫn đúng shape (H, 2).
        return repaired

    # --- Chuẩn hóa đầu vào ---
    # Chuyển điểm bắt đầu sang NumPy array.
    p = np.asarray(start, dtype=float)
    # Chuyển action chunk sang NumPy array.
    arr = np.asarray(chunk, dtype=float)

    # --- Giữ phần đầu an toàn dài nhất ---
    # Duyệt từng bước theo đúng thứ tự thực thi.
    for i, v in enumerate(arr):
        # Đóng gói một bước thành mảng (1, 2) để dùng lại các hàm kiểm tra.
        step = v[None, :]
        # Bước không an toàn nếu vi phạm speed/workspace hoặc đoạn quét chạm vật cản.
        if limit_reasons(p, step) or swept_collision(p, step, obstacles, margin=margin):
            # Dừng tại đây; bước này và mọi bước sau giữ nguyên [0, 0].
            break
        # Chép bước an toàn vào kết quả.
        repaired[i] = v
        # Cập nhật vị trí hiện tại cho bước kiểm tra tiếp theo.
        p = p + v

    # --- Trả kết quả ---
    # Trả chunk đã sửa.
    return repaired
    # END BONUS


# ============================================================================ Bonus · blend
def blend_switch(prev_step, chunk, n: int = 3) -> np.ndarray:
    """Soften a switch: step ``i < n`` becomes ``(1 - a) * prev_step + a * chunk[i]`` with ``a = (i + 1) / (n + 1)``;
    later steps are unchanged. ``prev_step`` is the last executed step ``(2,)``. Returns a new ``(H, 2)`` array.
    The blended chunk must still go through ``guard`` before it runs.
    """
    # BEGIN BONUS
    # --- Chuẩn hóa đầu vào ---
    # Chuyển bước đã thực thi gần nhất sang NumPy array.
    previous = np.asarray(prev_step, dtype=float)
    # Tạo bản sao của chunk để không sửa dữ liệu đầu vào.
    blended = np.array(chunk, dtype=float)

    # --- Trộn các bước đầu sau khi đổi quyền ---
    # Chỉ trộn tối đa n bước và không vượt quá chiều dài chunk.
    for i in range(min(n, len(blended))):
        # Trọng số của chunk mới tăng dần theo chỉ số bước.
        a = (i + 1) / (n + 1)
        # Nội suy tuyến tính giữa bước cũ và bước mới.
        blended[i] = (1.0 - a) * previous + a * blended[i]

    # --- Trả kết quả ---
    # Trả chunk đã làm mượt; vẫn phải qua guard trước khi chạy.
    return blended
    # END BONUS
