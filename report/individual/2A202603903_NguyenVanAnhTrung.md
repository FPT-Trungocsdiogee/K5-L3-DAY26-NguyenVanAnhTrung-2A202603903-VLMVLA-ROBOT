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
| E | <điền dự đoán E> | <điền> | <điền> | <điền> |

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
- Giới hạn của cảm biến (detector ngưỡng màu, sai số bán kính cột): đo lại sau khi chạy trên 10 seed tuning và eval, bán kính cột ước lượng 0,023–0,033 m (thật 0,030 m), tâm cột lệch 0,2–3,0 cm. Sai số tâm có thể lớn hơn biên 2,5 cm, nên biên này không đủ che sai số cảm nhận nếu không có `hand_r`. Vị trí khối lệch 0,007–0,28 cm. Detector dựa trên màu nên phụ thuộc vào cảnh mô phỏng có cột xanh, khối đỏ và ánh sáng ổn định; chưa kiểm tra ngoài điều kiện đó.

## 3. Trao quyền và dữ liệu (TN E)

Ba điều kiện expert trên seed eval. Mỗi ô: tới đích/5, takeover/lần, lỗi trong lượt chạy (`faults_run_mean`).

| `handback` | Đích dời | Operator | Tới đích | Takeover/lần | Lỗi/lượt |
|---|---|---|---|---|---|
| replan | không | expert | <điền> | <điền> | <điền> |
| replan | có | expert | <điền> | <điền> | <điền> |
| resume | có | expert | <điền> | <điền> | <điền> |

- So `resume` với `replan` khi đích dời, có đối chứng đích không dời: <điền>.
- Cơ chế: <điền vì sao `resume` gây thêm takeover; cái giá của `HOLD_STEPS`>.
- Dữ liệu: <điền số đoạn takeover mỗi lượt, cách dùng nhãn quyền trong dữ liệu kiểu LeRobot, một rủi ro khi học từ chúng>.

## 4. Giới hạn

Nêu 4 phần mô phỏng, mỗi phần một hệ quả cụ thể cho kết luận ở trên.

1. Policy: <điền>
2. Detector: <điền>
3. Operator: <điền>
4. Độ trễ: <điền>

## 5. Bonus

Chỉ giữ dòng bonus bạn đã làm. Xoá cả mục này nếu bỏ qua bonus.

- D · ensemble: <điền AUROC của bất đồng K mẫu và ACC, tỉ lệ chunk lỗi, chi phí đo>.
- G · độ trễ: <điền dòng đo `this_cpu` và dòng báo cáo `smolvla_orin`, số bước trễ, hệ quả>.
- F · jerk: <điền jerk tại chỗ đổi quyền và ở biên chunk thường, `n` mỗi nhóm>.
- Sửa chunk: <điền so takeover có và không sửa>.
- Operator mô phỏng có lỗi: <điền so expert với `SurrogateOperator`>.

## Ghi nhận hỗ trợ

<điền: công cụ AI, bạn học, tài liệu đã dùng, và dùng cho phần nào. Ghi "Không" nếu không dùng.>
