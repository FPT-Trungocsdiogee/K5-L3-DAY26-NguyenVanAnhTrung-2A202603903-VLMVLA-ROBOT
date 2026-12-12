# Báo cáo Day 26 · VLA có người giám sát · Nhánh Robot

- Họ tên: Nguyễn Văn Anh Trung
- MSSV: 2A202603903
- Repo: https://github.com/FPT-Trungocsdiogee/K5-L3-DAY26-NguyenVanAnhTrung-2A202603903-VLMVLA-ROBOT

Lấy số đo từ `src/robot/results.json` và `src/robot/results/*.csv`. Mọi kết quả là mô phỏng (2D numpy và MuJoCo Panda). Khi so sánh, ghi rõ **metric** (tới đích/5, va chạm/5, takeover/lần, `min_clearance`) và **điều kiện** (τ, biên, thiết kế guard, `handback`, đích có dời không, split tuning/eval).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Khi hạ tau, đổi 3 va chạm lấy 2 takeover | Guard bật, seed tuning: va chạm 0/5 ở cả 4 mức τ; takeover/lần 0,2 (τ = ∞; 0,05; 0,02) và 1,2 (τ = 0,01) | Sai về va chạm; đúng về hướng tăng takeover khi hạ τ xuống 0,01 | Với τ = ∞, guard đã cho 0/5 va chạm và 0 lỗi trong lượt chạy, nên hạ τ không còn va chạm nào để đổi; τ = 0,01 chỉ thêm takeover do cổng bất định |
| B | Guard một mình có thể giảm số va chạm xuống 0 vì các chunk có vật cản nằm trong guard sẽ bị loại bỏ | τ = ∞, không repair. Seed tuning: va chạm 0/5 ở cả 4 biên. Seed eval (biên 0): va chạm 1/5, tới đích 4/5 | Đúng trên tuning; sai trên eval | Guard chỉ thấy vật cản do detector báo, bán kính thường nhỏ hơn thật. Ở seed eval `16030913712141005321`, một chunk lỗi `drift` cách mép cột cảm nhận 0,016 m nên qua guard với biên 0, nhưng thực tế cắt vào cột 0,019 m |
| C | Guard điểm có thể cho ra kết quả tốt nhất là làm cho tay gắp vật chuẩn xác nhất, còn kết quả kém nhất, tức vật bị gắp trượt thuộc về không guard. | Seed tuning, nhấc được/5 (va chạm/5): `no_guard` 0 (2), `point_guard` 3 (1), `body_guard` 4 (0), `body_guard_tau` 4 (0) | Sai về thiết kế tốt nhất; đúng về `no_guard` kém nhất | Guard điểm coi tay là một điểm TCP, nên không chặn được trường hợp thân tay chạm cột khi TCP còn cách xa; guard thân phồng cột thêm 0,05 m |
| E | resume làm tốt hơn replan khi đích thay đổi vì khi đó replan phải plan lại từ điểm xuất phát, trong khi resume có thể thay đổi plan theo đích cũ | Seed eval, đích dời: cả hai tới đích 5/5; `resume` so với `replan`: takeover/lần 1,6 so với 1,0, lỗi/lượt 1,8 so với 0, số bước 86 so với 21 | Sai | `replan` không quay về điểm xuất phát: nó quan sát lại đích và lập kế hoạch từ vị trí hiện tại. `resume` không đổi kế hoạch mà giữ đích cũ |

## 1. Độ bất định và biên guard (TN A, B)

Seed tuning. Mỗi ô: tới đích / va chạm (trên 5), takeover/lần.

| τ | ∞ (tắt) | 0,05 | 0,02 | 0,01 |
|---|---|---|---|---|
| TN A | 5/0(/5), 0,2 | 5/0(/5), 0,2 | 5/0(/5), 0,2 | 5/0(/5), 1,2 |



| Biên (m) | 0 | 0,025 | 0,05 | 0,08 |
|---|---|---|---|---|
| TN B | 5/0(/5), 0,2 | 5/0(/5), 0,2 | 5/0(/5), 1,2 | 5/0(/5), 1,6 |
| `min_clearance` nhỏ nhất (m) | 0,018 | 0,018 | 0,027 | 0,038 |

- τ được chọn: 0,02 (chọn trên tuning theo tới đích, rồi ít va chạm, rồi ít takeover; hoà với 0,05 và ∞). Trên 5 seed eval: tới đích 5/5, va chạm 0/5, takeover/lần 0,4 (bất định 0,2; guard 0,2), `min_clearance` nhỏ nhất 0,011 m.
- Biên được chọn: 0. Trên 5 seed eval: tới đích 4/5, va chạm 1/5, takeover/lần 0,2 (đều do guard), lỗi trong lượt chạy 0,2/lượt, `min_clearance` nhỏ nhất −0,006 m.
- Đánh đổi va chạm ↔ takeover: trên tuning không có va chạm nào ở cả 4 biên, nên tăng biên từ 0 lên 0,08 chỉ làm takeover/lần tăng từ 0,2 lên 1,6, đổi lại `min_clearance` tăng từ 0,018 lên 0,038 m. Tập tuning vì vậy không phân biệt được biên 0 với biên an toàn hơn, và trên eval biên 0 dẫn tới 1/5 va chạm.
- Vì sao guard một mình (TN B) khác guard + τ (TN A): guard chỉ xét hình học của chunk đề xuất so với vật cản cảm nhận được, nên bỏ sót chunk lỗi khi detector báo bán kính nhỏ hơn thật. Cổng τ xét độ bất đồng giữa 5 mẫu, không phụ thuộc detector. Cùng seed eval `16030913712141005321`, TN A (τ = 0,02; biên 0,025) takeover do bất định và tới đích, còn TN B (biên 0) va chạm; chunk lỗi ở TN B có u = 0,36, lớn hơn nhiều so với τ = 0,02. Hai lượt khác cả τ lẫn biên: chẩn đoán sau eval (không dùng để chọn biên) cho thấy biên 0,025 cũng đủ để guard loại chunk đó, vì khoảng cách cảm nhận là 0,016 m.

## 2. Tay Panda (TN C)

Seed tuning. Mỗi ô: tới đích / va chạm (trên 5), takeover/lần.

| Thiết kế | `no_guard` | `point_guard` | `body_guard` | `body_guard_tau` |
|---|---|---|---|---|
| Nhấc được / va chạm (trên 5), takeover/lần | 0/2, 0,0 | 3/1, 11,0 | 4/0, 12,6 | 4/0, 12,6 |
| Lỗi trong lượt chạy | 7,2 | 1,6 | 2,0 | 2,0 |
| `min_clearance` nhỏ nhất của TCP (m) | 0,033 | 0,081 | 0,084 | 0,084 |

- Thiết kế được chọn và số eval: `body_guard` (chọn trên tuning, hoà với `body_guard_tau`). Seed eval: nhấc được 3/5, va chạm 0/5, takeover/lần 14,8 (đều do guard), lỗi trong lượt chạy 2,8, `min_clearance` 0,084 m.
- `body_guard_tau` trùng `body_guard` vì cổng τ không hoạt động trên tay: `chunk_uncertainty` trong `solution.py` chỉ nhận chunk shape (H, 2), còn chunk của tay là (H, 3), nên hàm trả 0 cho mọi chunk. Kết quả này vì vậy không cho biết τ = 0,02 có ích hay không trên tay (áp dụng cho cả C2).
- Vì sao guard điểm thua guard thân: guard báo va chạm khi TCP cách tâm cột cảm nhận không quá `r_cột + hand_r + biên`. Với r_cột ≈ 0,03 và biên 0,025, ngưỡng là khoảng 0,055 m ở guard điểm và 0,105 m ở guard thân. Ở seed tuning `9332514353689892747`, `point_guard` va chạm dù TCP chưa bao giờ gần mặt cột hơn 0,081 m (khoảng 0,11 m tính từ tâm), tức phần thân tay chạm cột ở ngoài vùng guard điểm kiểm tra; `body_guard` ở cùng seed không va chạm. Khoảng hở 0,081 m này cũng lớn hơn `hand_r` = 0,05, nên `hand_r` chỉ là xấp xỉ thân tay, không bảo đảm hết va chạm.
- C2, khối dời 4 cm, seed eval: `replan` nhấc được 3/5, va chạm 0/5, takeover/lần 20,2 (guard 19,2 + 1 lần operator dừng), 448 bước; `resume` 0/5, va chạm 0/5, takeover/lần 16,0 (guard 15,0 + 1), 319 bước. Tuning cùng xu hướng: 4/5 so với 0/5. Giải thích: `resume` chạy tiếp kế hoạch cũ, nhắm vào vị trí khối trước khi bị dời, nên cả 10 lượt đều trượt. `replan` quan sát lại khối và lập kế hoạch từ tư thế hiện tại; cái giá là thêm khoảng 129 bước (khoảng 2,6 s) và 4,2 takeover mỗi lượt, gồm cả việc lùi về home khi tay che khối (3/5 lượt eval) và vòng qua đỉnh cột (2/5 lượt).
- Giới hạn của cảm biến (detector ngưỡng màu, sai số bán kính cột):đo lại sau khi chạy trên 10 seed tuning và eval, bán kính cột ước lượng 0,023–0,033 m (thật 0,030 m), tâm cột lệch 0,2–3,0 cm. Sai số tâm có thể lớn hơn biên 2,5 cm, nên biên này không đủ che sai số cảm nhận nếu không có `hand_r`. Vị trí khối lệch 0,007–0,28 cm. Detector dựa trên màu nên phụ thuộc vào cảnh mô phỏng có cột xanh, khối đỏ và ánh sáng ổn định; chưa kiểm tra ngoài điều kiện đó.

## 3. Trao quyền và dữ liệu (TN E)

Ba điều kiện expert trên seed eval. Mỗi ô: tới đích/5, takeover/lần, lỗi trong lượt chạy (`faults_run_mean`).

| `handback` | Đích dời | Operator | Tới đích | Takeover/lần | Lỗi/lượt |
|---|---|---|---|---|---|
| replan | không | expert | 5/5 | 1,0 | 0 |
| replan | có | expert | 5/5 | 1,0 | 0 |
| resume | có | expert | 5/5 | 1,6 | 1,8 |

- So `resume` với `replan` khi đích dời, có đối chứng đích không dời (τ = 0,02; biên 0,05; đích dời 0,15; không lượt nào va chạm): `replan` khi đích dời có takeover/lần bằng đối chứng (eval 1,0 và 1,0; tuning 1,2 và 1,2), còn `resume` cao hơn (1,6 ở cả eval và tuning). Số bước trên eval là 17 (đối chứng), 21 (`replan`) và 86 (`resume`); tuning cùng xu hướng, lỗi/lượt của `resume` là 2,6. Đích chỉ dời sau takeover đầu tiên, nên ở 1/5 lượt eval (và 1/5 lượt tuning) không có takeover và đích không dời.
- Cơ chế: sau hand-back, `resume` giữ belief đích cũ, nên policy lái về chỗ không còn là đích (đích dời 0,15, lớn hơn dung sai tới đích 0,04). Chẩn đoán chạy lại 10 seed: cả 8 lượt `resume` có đích dời đều kết thúc bằng một chunk takeover của expert, là bên biết đích thật. Vì vậy 5/5 của `resume` dựa vào việc cổng được kích hoạt thêm lần nữa; càng chờ lâu (tới 216 bước ở một seed eval) thì càng nhiều chunk lỗi được chạy. `replan` trả giá bằng `HOLD_STEPS` = 2 bước đứng yên (40 ms) mỗi lần hand-back, kể cả khi đích không dời (lượt đối chứng có hand-back mất 18 bước thay vì 16).
- Dữ liệu: số đoạn takeover trung bình mỗi lượt trên eval là 1,4 (`resume`), 1,0 (`replan`, đích dời) và 1,0 (đối chứng); trên tuning là 1,2 ở cả ba. Trong dữ liệu kiểu LeRobot, mỗi frame có thể thêm cột `authority` (`policy`, `takeover`, `hold`) và `trigger` (`uncertainty`, `guard`): lấy đoạn `takeover` làm mẫu sửa lỗi (tăng trọng số khi fine-tune), bỏ frame `hold` để policy không học đứng yên, và lọc frame `policy` sau `resume` vì chúng hướng về đích cũ. Một rủi ro: expert dùng đích và vật cản thật mà policy không quan sát được, nên policy học từ các đoạn takeover có thể không đủ thông tin để chọn đúng hành động đó.

## 4. Giới hạn

Nêu 4 phần mô phỏng, mỗi phần một hệ quả cụ thể cho kết luận ở trên.

1. Policy: không phải VLA thật mà là planner của expert (ước lượng bán kính vật cản nhỏ đi 30%) cộng nhiễu và lỗi tiêm vào với xác suất 0,3; 5 mẫu được sinh bằng công thức, không lấy từ một mô hình sinh. Hệ quả: ở lỗi `drift`, mỗi mẫu lệch một góc riêng nên độ bất định tách được lỗi theo đúng thiết kế, còn `spike` và `stale` giống nhau ở cả 5 mẫu nên chỉ guard bắt được. Một VLA thật có thể sai mà các mẫu vẫn đồng thuận, khi đó τ = 0,02 chọn ở TN A không bảo đảm bắt được lỗi.
2. Detector: ở 2D, vật cản cảm nhận là vật cản thật cộng nhiễu tâm (độ lệch chuẩn 0,012) và bán kính chỉ bằng 0,35–0,8 bán kính thật; ở tay Panda là ngưỡng màu trên cảnh mô phỏng. Không lượt nào mô phỏng việc bỏ sót hẳn vật cản. Hệ quả: biên chọn ở TN B và thứ hạng `body_guard` hơn `point_guard` ở TN C chỉ đúng với mức sai số này; nếu detector bỏ sót cột thì guard sẽ cho chunk đâm vào cột đi qua.
3. Operator: takeover do một expert lập trình sẵn thực hiện, phản ứng tức thì, không nhiễu; ở 2D nó biết vật cản và đích thật, ở tay Panda nó chạy kế hoạch chuẩn của teacher và không qua guard. Hệ quả: takeover/lần chỉ đếm số lần chuyển quyền, chưa tính công sức và thời gian phản ứng của người; 5/5 của `resume` ở TN E dựa vào expert này, với người thật (chậm, có sai lệch) kết quả có thể thấp hơn.
4. Độ trễ: TN A, B, C, E không tính thời gian suy luận (`latency` = 0), tức thế giới đứng chờ trong lúc policy lấy 5 mẫu và guard kiểm tra, quyền được chuyển ngay ở đầu chunk; ở 2D tuổi quan sát chỉ là số ngẫu nhiên 10–60 ms, trừ lỗi `stale`, còn ở tay Panda không mô phỏng tuổi quan sát. Hệ quả: số va chạm và chi phí `HOLD_STEPS` = 40 ms là con số lạc quan; với suy luận thật mất thời gian, robot sẽ hành động trên quan sát cũ hơn và việc lấy 5 mẫu làm vòng điều khiển chậm thêm.

## 5. Bonus

Chỉ giữ dòng bonus bạn đã làm. Xoá cả mục này nếu bỏ qua bonus.

- D · ensemble (policy học được, 5 seed tuning, `n_exec` = 4, không tiêm lỗi): AUROC phát hiện chunk lỗi là 0,71 với bất đồng K = 5 mẫu và 0,63 với ACC; tỉ lệ chunk lỗi 0,28; chi phí đo trên CPU này (trung vị) 0,068 ms cho K = 5 và 0,029 ms cho K = 1. Với τ = 0,01 và 0,02, K = 5 tới đích 5/5, va chạm 0/5 (takeover/lần 2,4 và 1,2); ACC ở mọi τ đã thử chỉ đạt 4/5, va chạm 1/5. Ở τ = 0,02 hai cách tốn takeover bằng nhau (1,2) nhưng chỉ K = 5 tránh được va chạm.
- G · độ trễ (τ = 0,02, 5 seed tuning, không tiêm lỗi): `this_cpu` đo được 0,065 ms → trễ 1 bước; `smolvla_orin` là số báo cáo trong tài liệu (không đo), 200 ms → trễ 10 bước. Trễ 1 bước không đổi số va chạm và takeover so với không trễ, chỉ thêm khoảng 2–3 bước mỗi lượt; `n_exec` = 8 vẫn va chạm 1/5 còn `n_exec` = 4 là 0/5. Trễ 10 bước làm takeover/lần tăng từ 1,2 lên 4,0 (`n_exec` = 4) và từ 0,4 lên 2,0 (`n_exec` = 8): tuổi quan sát vượt ngưỡng `stale` 100 ms, nên ở cả 10 lượt mọi chunk đều bị takeover. Vì vậy 5/5 và 0 va chạm ở `smolvla_orin` là kết quả của expert, không phải của policy.
- F · jerk (τ = 0,02, `n_exec` = 8, 5 seed tuning): trung bình jerk lớn nhất quanh chỗ đổi quyền là 0,071 (`n` = 2), quanh biên chunk thường là 0,042 (`n` = 5). Jerk lúc đổi quyền cao hơn, nhưng cả 2 lần đổi quyền đến từ cùng một seed, còn biên chunk thường ở một seed khác lên tới 0,091, nên chưa đủ để kết luận.
- Sửa chunk (τ = ∞, 5 seed tuning): thay takeover bằng `repair_chunk` (giữ phần đầu an toàn, phần còn lại đứng yên) làm takeover/lần giảm từ 0,2 / 0,2 / 1,2 / 1,6 xuống 0 / 0 / 0,2 / 0,6 ở biên 0 / 0,025 / 0,05 / 0,08, vẫn tới đích 5/5 và va chạm 0/5. Đổi lại robot chậm và kẹt hơn khi biên lớn: ở biên 0,08 số lần guard kích hoạt mỗi lượt tăng từ 1,6 lên 20, số bước từ 17 lên 176 và lỗi trong lượt chạy từ 0 lên 4,8.
- Operator mô phỏng có lỗi (τ = 0,02, biên 0,05, đích dời, seed eval): so với expert, `SurrogateOperator` (có nhiễu và trễ phản ứng) giữ `replan` ở 5/5 nhưng takeover/lần tăng từ 1,0 lên 1,2 và số bước từ 21 lên 24, còn `resume` giảm còn 4/5 (1 timeout), số bước từ 86 lên 98; không điều kiện nào va chạm. Trên tuning, surrogate lại không kém expert (takeover/lần 1,0 so với 1,2 ở `replan`, 1,4 so với 1,6 ở `resume`), nên với 5 seed đây mới chỉ là dấu hiệu.

## Ghi nhận hỗ trợ

Github Copilot: Gợi ý code cho các todo 1-10
Claude Code: Tổng hợp báo cáo và gợi ý code cho todo bonus
