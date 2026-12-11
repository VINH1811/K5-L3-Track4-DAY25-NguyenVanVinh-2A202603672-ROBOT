# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Nguyễn Văn Vinh
- MSSV: 2A202603672
- Repo: https://github.com/VINH1811/K5-L3-Track4-DAY25-NguyenVanVinh-2A202603672-ROBOT

Lấy số đo từ `src/robot/results.json` và `src/robot/results/*.csv`. Commit lời giải dùng để chạy mọi thí nghiệm: `0188a94` (`solution_sha = c72a8d82da2a`), Python 3.11.9, NumPy 2.4.6. Mỗi thí nghiệm chạy đúng một lần (`attempt = 1`). Với phép tính tay, mình ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng numpy 2D của lab. Khi so sánh hay xếp hạng, mình ghi rõ **metric** (tỉ lệ tới đích, thời gian TB, CTE rms, khoảng hở nhỏ nhất...) và **điều kiện** (`v_ref` m/s, `l_d` m, bề rộng hành lang m).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | "Ở v_ref 0,6 m/s, l_d = 0,3 m sẽ cho tỉ lệ tới đích cao nhất với cả 4 planner vì robot bám sát đường đã làm phồng 0,25 m; l_d = 1,0 m làm pure pursuit cắt góc quanh vật cản nên khoảng hở nhỏ nhất xuống dưới 0 và va chạm ở một vài phòng, nhất là với đường đã làm mượt vì đường mượt đi sát mép vùng làm phồng. Cặp được chọn có thể là A* + làm mượt hoặc RRT* + làm mượt với l_d 0,3 m vì đường ngắn hơn nên thời gian TB nhỏ nhất; RRT* lập kế hoạch chậm hơn A* cỡ vài chục lần (hàng trăm ms so với vài chục ms)." (18:55:43) | Ở `v_ref` 0,6 m/s, `l_d` 0,3 m: cả 4 planner tới đích 5/5. `l_d` 1,0 m: A* 1/5, A* + làm mượt 3/5, RRT* 4/5, RRT* + làm mượt 4/5. Chọn A* + làm mượt, `l_d` 0,3 m (12,38 s TB). Lập kế hoạch: A* 18,4 ms, RRT* 572,2 ms (trung vị) | Phần lớn đúng; sai ở "nhất là với đường đã làm mượt" | `l_d` lớn cắt góc, khoảng hở xuống −0,017 m. Nhưng planner va chạm nhiều nhất là **A* thô** (4/5 va chạm ở `l_d` 1,0 m), không phải đường làm mượt: A* thô có góc 45°/90° sát mép vùng làm phồng, nên pure pursuit cắt sâu hơn. RRT* chậm hơn A* khoảng 31 lần (572,2 / 18,4), đúng bậc dự đoán. |
| B | "Ranh giới giữa tới đích và va chạm có dạng l_d tối đa tăng theo bề rộng W: ở góc hành lang pure pursuit nhắm điểm cách l_d phía sau góc nên robot đi theo dây cung cắt góc, độ lệch khỏi tâm cỡ l_d·cos(θ/2) với góc rẽ 60-110°, phải nhỏ hơn phần trống W/2 − 0,2 m. Mình đoán quan hệ gần đúng l_d ≲ W − 0,3 m: W = 0,6 m chỉ l_d 0,2-0,4 m tới đích, W = 1,0 m tới đích tới khoảng l_d 0,8 m, W = 1,6 m hầu như mọi l_d tới đích ở v_ref 0,6 m/s. choose sẽ chọn l_d nhỏ ở hành lang hẹp và l_d lớn hơn khi W lớn vì l_d lớn đi nhanh hơn; bám đường A* thay tâm hành lang làm ranh giới hẹp lại." (18:56:08) | `l_d` lớn nhất còn 5/5 tới đích: 0,4 / 0,6 / 0,8 / 1,0 / 1,2 / 1,4 m ở `W` = 0,6 / 0,8 / 1,0 / 1,2 / 1,4 / 1,6 m, tức `l_d ≲ W − 0,2 m`. Với đường A*: chỉ `l_d` 0,2 m tới đích 5/5 ở mọi `W` | Đúng về hình dạng và chiều; lệch hằng số 0,1 m | Quan hệ tuyến tính đúng, nhưng hằng số thật là 0,2 m chứ không phải 0,3 m. Các ví dụ của dự đoán khớp đúng ở `W` 0,6 / 1,0 / 1,6 m. Dự đoán "đường A* làm ranh giới hẹp lại" đúng, và hẹp hơn mình nghĩ rất nhiều. Công thức `l_d·cos(θ/2)` trong dự đoán là xấp xỉ thô; mục 3 có phép tính đúng hơn. |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: 117/200 điểm với tới được, sai số FK lớn nhất 3,89·10⁻¹⁶ m. Số điểm kỳ vọng theo vành khuyên `|l1 − l2| ≤ r ≤ l1 + l2` (tức 0,1 m ≤ r ≤ 0,7 m): 117, khớp.
- Điểm `(0,5; 0,2)`: r² = 0,29, nên `cos q2 = (r² − l1² − l2²) / (2 l1 l2) = (0,29 − 0,16 − 0,09) / 0,24 = 0,1667`, suy ra `|q2| = 80,41°`. Vì `0 < r = 0,539 m < 0,7 m`, có **2 nghiệm**:
  - khuỷu trên (`elbow_up`, `q2 ≤ 0`): `(q1, q2) = (0,9620; −1,4033)` rad = (55,12°; −80,41°);
  - khuỷu dưới: `(q1, q2) = (−0,2010; 1,4033)` rad = (−11,52°; 80,41°).

  Hai nghiệm có `q2` trái dấu vì `cos q2` chỉ xác định `|q2|`. Khuỷu nằm ở hai phía đối xứng của đường nối gốc với điểm đích, và `q1` bù lại góc `atan2(l2 sin q2, l1 + l2 cos q2)` theo hai chiều. Cả hai nghiệm đều cho FK = (0,5; 0,2).
- Một vật cản điểm sau khi làm phồng 0,25 m trên lưới 0,05 m: bán kính bằng 0,25 / 0,05 = 5 ô. Một ô bị chiếm khi `di² + dj² ≤ 25`. Đếm theo từng hàng `di = 0, ±1, …, ±5`, số ô là `11 + 2·(11 + 9 + 9 + 9 + 7 + 1) = 11 + 2·35 = 81` ô (code `inflate_grid` cũng cho 81). Diện tích hình tròn tương ứng là π·25 ≈ 78,5 ô. Làm phồng bằng bán kính robot (0,2 m) cộng biên 0,05 m nghĩa là "tâm robot ở ô trống" tương đương "thân robot cách vật cản ít nhất 0,05 m". Nhờ vậy planner được coi robot như một điểm (không gian cấu hình).

## 2. Planner × controller (TN A)

Seed tuning, `v_ref` = 0,6 m/s. Mỗi ô: tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s).

| Planner | `l_d` = 0,3 m | `l_d` = 0,6 m | `l_d` = 1,0 m | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* | 5 / 0, 12,82 s | 3 / 2, 12,47 s | 1 / 4, 10,75 s | 18,4 | 14,07 |
| A* + làm mượt | **5 / 0, 12,38 s** | 4 / 1, 12,90 s | 3 / 2, 13,37 s | 46,8 | 7,93 |
| RRT* | 5 / 0, 12,73 s | 5 / 0, 13,11 s | 4 / 1, 14,28 s | 572,2 | 5,51 |
| RRT* + làm mượt | 5 / 0, 12,62 s | 5 / 0, 13,02 s | 4 / 1, 14,03 s | 605,3 | 6,59 |

Khoảng hở nhỏ nhất trên 5 phòng (m): A* 0,048 / −0,006 / −0,017; A* + làm mượt 0,032 / −0,006 / −0,005; RRT* 0,066 / 0,038 / −0,011; RRT* + làm mượt 0,042 / 0,043 / −0,005 (theo `l_d` 0,3 / 0,6 / 1,0 m). Biểu đồ: `src/robot/figures/matrix_bars.png`.

- **Cặp được chọn trên seed tuning:** A* + làm mượt, `l_d` = 0,3 m. Theo quy tắc `choose`, bốn cặp ở `l_d` 0,3 m đều 5/5, và cặp này có thời gian TB nhỏ nhất (12,38 s). Trên 5 seed eval: tới đích 5/5, thời gian TB 13,76 s, CTE rms trung vị 0,026 m (0,025781), khoảng hở nhỏ nhất 0,066 m (0,06587), lập kế hoạch trung vị 59,7 ms.
- **Thời gian lập kế hoạch:** ở cùng 5 phòng tuning, A* mở rộng 289–4387 ô (`n_expanded`; 1704 / 2739 / 4387 / 289 / 2121), trung vị 18,4 ms. RRT* luôn chạy đủ 1500 vòng và tạo 905–1027 nút (`n_nodes`), trung vị 572,2 ms, tức chậm hơn khoảng 31 lần. Làm mượt cộng thêm khoảng 28 ms cho A* (46,8 ms) và 33 ms cho RRT* (605,3 ms), vì mỗi lần thử cắt tắt phải kiểm một đoạn trên lưới. RRT* chậm vì mỗi nút mới phải kiểm đoạn trống tới nhiều hàng xóm trong bán kính 1 m (chọn cha và nối lại). A* chỉ duyệt lưới 200 × 200 với heuristic octile.
- **Cơ chế của các lượt va chạm.** Cả 11 lượt va chạm đều ở `l_d` ≥ 0,6 m, có khoảng hở nhỏ nhất từ −0,017 đến −0,000 m và `cte_max` từ 0,063 đến 0,412 m. Làm phồng 0,25 m chỉ chừa biên 0,05 m giữa thân robot và vật cản khi tâm robot nằm đúng trên đường. Đường A* (và đường đã cắt tắt) lại đi sát mép vùng làm phồng, vì đường ngắn nhất luôn ôm vật cản. Vậy chỉ cần lệch quá khoảng 0,05 m (trừ thêm sai số rời rạc của lưới, nửa đường chéo ô ≈ 0,035 m) về phía vật cản là va chạm.
  - Phép tính: pure pursuit ở một góc có góc trong `φ` sẽ chạy theo dây cung tới điểm cách `l_d`. Khi robot và điểm đích đối xứng qua đỉnh góc, khoảng cách từ đỉnh tới dây cung là `(l_d/2)·cot(φ/2)`. Với góc rẽ 90° (`φ` = 90°): `l_d` = 0,3 m cắt 0,15 m, `l_d` = 1,0 m cắt 0,50 m. Đây là chặn trên; robot thật lệch ít hơn vì quay dần, ví dụ `cte_max` đo được 0,137 m ở seed …5968 với A* `l_d` 0,6 m. Cả hai đều lớn hơn biên 0,05 m nếu góc đó nằm cạnh vật cản.
  - Bằng chứng từ độ cong: A* thô có độ cong lớn nhất trung vị 14,07 1/m (bán kính ≈ 0,07 m, tức các góc gãy 45°/90°), trong khi RRT* chỉ 5,51 1/m. A* thô va chạm 2/5 ở `l_d` 0,6 m và 4/5 ở `l_d` 1,0 m; RRT* tới đích 5/5 ở `l_d` 0,6 m và va chạm 1/5 ở `l_d` 1,0 m. Ngoài ra RRT* không ôm sát vật cản như A*: khoảng hở nhỏ nhất ở `l_d` 0,3 m là 0,066 m so với 0,048 m của A*.
  - Seed tuning …5968 gây 5/11 lượt va chạm: A* và A* + làm mượt ở `l_d` 0,6 và 1,0 m, RRT* ở `l_d` 1,0 m, tại t ≈ 2,6–4,6 s. Đây là đoạn đầu: robot xuất phát với hướng ngẫu nhiên, phải quay rồi vòng qua một vật cản gần điểm xuất phát.

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu = tâm hành lang, `v_ref` = 0,6 m/s. Mỗi ô: số lượt tới đích trên 5. Mọi lượt không tới đích đều là `collision` (không có `timeout`).

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn | Eval |
|---|---|---|---|---|---|---|---|---|---|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 | 5/5 |
| 1,0 | 5 | 5 | 5 | 5 | 2 | 0 | 0 | 0,8 | 5/5 |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 2 | 0 | 1,0 | 5/5 |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 4 | 1,2 | 5/5 |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 |

Eval (`l_d` đã chọn, 5 hành lang eval): thời gian TB 19,35 / 19,17 / 19,05 / 18,89 / 18,83 / 18,83 s và khoảng hở nhỏ nhất 0,012 / 0,049 / 0,047 / 0,038 / 0,048 / 0,148 m, theo `W` từ 0,6 đến 1,6 m. Heatmap: `src/robot/figures/phase_heatmap.png`.

- **Quan hệ gần đúng của ranh giới:** `l_d` lớn nhất còn 5/5 tới đích tăng đúng 0,2 m khi `W` tăng 0,2 m, tức **`l_d ≲ W − 0,2 m`** (ô 0,6 → 0,4; 0,8 → 0,6; 1,0 → 0,8; 1,2 → 1,0; 1,4 → 1,2; 1,6 → 1,4). Ranh giới có độ dày khoảng một bước lưới: các ô ngay sau ranh giới có 2/5 (`W` 1,0 m, `l_d` 1,0 m; `W` 1,2 m, `l_d` 1,2 m) hoặc 4/5 (`W` 1,4 m, `l_d` 1,4 m), vì góc rẽ của 5 hành lang khác nhau (60–110°).
- **Giải thích hình học.** Ở một góc của tâm hành lang với góc trong `φ = 180° − góc rẽ`, góc trong của tường nằm trên đường phân giác, cách đỉnh `D = (W/2) / sin(φ/2)`. Pure pursuit cắt góc theo dây cung dài `l_d`; ở thế đối xứng, dây cung cách đỉnh `(l_d/2)·cot(φ/2)` về phía góc trong. Robot (bán kính `R` = 0,2 m) chạm tường khi `D − (l_d/2)·cot(φ/2) < R`, tức là `l_d > l_d* = W / cos(φ/2) − 2R·tan(φ/2)`.
  - Góc rẽ 90° (`φ` = 90°): `l_d* = 1,414·W − 0,4`. Với `W` = 0,6 m: `l_d*` = 0,45 m, nằm giữa ô cuối 5/5 (0,4) và ô đầu va chạm (0,6). Với `W` = 1,0 m: `l_d*` = 1,01 m, đúng chỗ đo được 2/5 ở `l_d` 1,0 m.
  - Góc rẽ 110° (`φ` = 70°): `l_d* = 1,221·W − 0,28`. Với `W` = 1,4 m: `l_d*` = 1,43 m, sát ô 4/5 ở `l_d` 1,4 m. Góc gắt hơn làm `l_d*` nhỏ hơn, nên hành lang có góc gắt nhất quyết định ranh giới.
  - Trên dải `W` 0,6–1,6 m, hai đường `1,22·W − 0,28` và `1,41·W − 0,4` kẹp quanh quan hệ đo được `W − 0,2`. Hệ số > 1 không lộ rõ vì lưới `l_d` thô (bước 0,2 m) và vì robot quay dần chứ không đi đúng dây cung.
- **Khi nào quan hệ này có thể sai, và kiểm thế nào:**
  1. **Tốc độ khác.** Ở `v_ref` cao hơn, giới hạn gia tốc góc (6 rad/s²) và `ω ≤ 2 rad/s` làm robot quay chậm hơn so với quãng đi, nên robot văng ra góc ngoài và có thể chạm tường ngoài dù `l_d` nhỏ. Quan hệ khi đó phụ thuộc cả `v_ref`. Cách kiểm: gọi `experiments.phase_map(seeds_tuning, v_ref=0.8)` trong một script riêng và so ranh giới (chưa chạy, đây là đề xuất).
  2. **Đường A* thay tâm hành lang.** Kết quả bonus đo được: với đường A*, chỉ `l_d` 0,2 m tới đích 5/5 ở mọi `W`; `l_d` 0,4 m còn 1–5/5, và từ `l_d` 0,6 m hầu như va chạm hết (trừ `W` 1,6 m: 2/5 ở 0,6 m và 1/5 ở 0,8 m). Lý do: đường A* ôm sát góc trong ở biên làm phồng (0,05 m), nên không còn phần trống `W/2 − R` để cắt góc. Ranh giới không còn phụ thuộc `W` mà phụ thuộc biên làm phồng.
- **`l_d` chọn tăng theo `W`** (0,4 → 0,6 → 0,8 → 1,0 → 1,2 → 1,2 m). Quy tắc `choose` ưu tiên tỉ lệ tới đích trước, rồi thời gian TB nhỏ nhất. Trong vùng 5/5, `l_d` lớn hơn đi nhanh hơn vì robot cắt góc và ít phải giảm tốc do kẹp `ω` (ở `W` 1,6 m: 20,7 s với `l_d` 0,2 m, 18,7 s với `l_d` 1,0–1,2 m). Vậy `choose` chọn đúng ô 5/5 nằm sát ranh giới nhất, trừ `W` 1,6 m: `l_d` 1,2 m (18,7 s) nhanh hơn 1,4 m (18,8 s). Hệ quả là khoảng hở trên eval rất nhỏ (0,012 m ở `W` 0,6 m): thiết lập được chọn nằm ngay cạnh ranh giới va chạm.

## 4. Giới hạn

1. **Chỉ là mô phỏng numpy 2D.** Robot tròn, unicycle 20 Hz có giới hạn gia tốc, không trượt bánh, không động lực học, va chạm kiểm bằng SDF chính xác, pose robot biết hoàn hảo. Biên an toàn 0,05 m và các va chạm ở khoảng hở −0,000 đến −0,017 m đều nhỏ hơn sai số định vị thực tế (vài cm), nên trên robot thật các cặp "5/5" ở TN A có thể vẫn va chạm.
2. **Chỉ một tốc độ 0,6 m/s và một lưới tham số.** Cả TN A và TN B cố định `v_ref` = 0,6 m/s, làm phồng 0,25 m và lưới `l_d` bước 0,2–0,4 m. Quan hệ `l_d ≲ W − 0,2 m` chỉ có độ phân giải 0,2 m và chưa được kiểm ở tốc độ khác (xem mục 3).
3. **Mẫu nhỏ.** 5 phòng / 5 hành lang mỗi split. Các xếp hạng theo thời gian (ví dụ A* + làm mượt 12,38 s so với RRT* + làm mượt 12,62 s ở `l_d` 0,3 m) chênh nhau chưa tới 0,3 s trên 5 phòng, nên không đủ để khẳng định cặp nào nhanh hơn một cách tổng quát. RRT* còn phụ thuộc seed của `rng`.

**Thảo luận diffusion planner.** Một planner học từ dữ liệu (diffusion) vẫn trả về một chuỗi waypoint cho pure pursuit bám, nên phần controller trong TN B (quan hệ giữa `l_d`, `W` và góc rẽ) vẫn đúng: nó chỉ phụ thuộc hình học của đường tham chiếu và phần trống hai bên. TN A thì có thể đổi: nếu đường diffusion mượt hơn và cách xa vật cản hơn A* (ví dụ học từ quỹ đạo người lái giữ khoảng cách), `l_d` lớn sẽ an toàn hơn. Nhưng nếu nó sinh waypoint đôi khi xuyên qua vùng làm phồng, vì không có ràng buộc va chạm cứng, thì tỉ lệ va chạm sẽ tăng ở mọi `l_d`. Cần kiểm lại bằng chính khoảng hở nhỏ nhất và độ cong như ở TN A.

## 5. Bonus

- **Bản đồ tự dựng + lập lại kế hoạch** (`noise`, 5 seed tuning, `l_d` 0,6 m, `v_ref` 0,6 m/s, lập lại kế hoạch mỗi 1 s): tới đích 3/5, 2/5, 2/5, 4/5 ở nhiễu 0 / 0,02 / 0,05 / 0,1 m. So với TN A ở cùng `l_d` 0,6 m với bản đồ biết trước: A* 3/5, A* + làm mượt 4/5. Đường của `navigate_replan` là A* trên lưới LiDAR rồi cắt tắt, nên tỉ lệ 3/5 ở nhiễu 0 bằng đúng A* có bản đồ. Không có xu hướng giảm theo nhiễu: nhiễu 0,1 m lại tốt nhất (4/5), vì điểm chạm bị rải rộng hơn làm vùng làm phồng dày thêm, đẩy đường ra xa vật cản (map_hits tăng, ví dụ seed …5589: 334 ô ở nhiễu 0 so với 1788 ô ở nhiễu 0,1 m, và lượt đó tới đích ở 0,1 m).
- **Phân tích một lượt hỏng:** seed tuning …5968 va chạm ở cả 4 mức nhiễu, tại t = 2,55 s (3 lần lập kế hoạch) ở nhiễu 0 / 0,05 / 0,1 m và t = 4,10 s ở 0,02 m. Khoảng hở nhỏ nhất −0,002 / −0,015 / −0,012 / −0,006 m. Cùng seed này ở TN A với bản đồ biết trước, A* và A* + làm mượt ở `l_d` 0,6 m cũng va chạm tại t ≈ 2,75–2,80 s. Giả thuyết: nguyên nhân không phải bản đồ LiDAR mà là controller. Robot xuất phát gần một vật cản, đường A* ôm mép vùng làm phồng, và `l_d` 0,6 m cắt góc quá biên 0,05 m (cùng cơ chế mục 2). Cách kiểm: chạy lại `navigate_replan` với `l_d` 0,3 m trên seed này (chưa chạy vì `noise_sweep` cố định `l_d` 0,6 m).
- **Ranh giới với đường A*:** xem mục 3. Ở cùng `v_ref` 0,6 m/s, với tâm hành lang thì `l_d ≲ W − 0,2 m`. Với đường A* thì chỉ `l_d` 0,2 m an toàn ở mọi `W`. Ví dụ `W` 1,0 m: tâm hành lang 5/5 tới `l_d` 0,8 m, đường A* chỉ 5/5 ở 0,2 m và 2/5 ở 0,4 m.
- **Trình bày:** `src/robot/figures/phase_heatmap.png` (heatmap tới đích theo `W × l_d` cho tâm hành lang và đường A*, kèm đường `l_d = W − 0,2 m`) và `src/robot/figures/matrix_bars.png` (tới đích và khoảng hở nhỏ nhất của TN A). Cả hai vẽ từ `results/*.csv` bằng `src/robot/figures/plot.py` (cần `matplotlib`, chỉ cài trong `.venv`).

## Ghi nhận hỗ trợ

<điền: công cụ AI, bạn học, tài liệu đã dùng, và dùng cho phần nào. Ghi "Không" nếu không dùng.>

# Nhánh phụ: AV

- Họ tên: Nguyễn Văn Vinh
- MSSV: 2A202603672 (cùng MSSV với nhánh Robot)
- Repo: https://github.com/VINH1811/K5-L3-Track4-DAY25-NguyenVanVinh-2A202603672-ROBOT

Lấy số đo từ `src/av/results.json` và `src/av/results/*.csv`. Commit lời giải dùng cho mọi lệnh: `1ff7a51` (`solution_sha = 96ef61d04990`), mỗi thí nghiệm chạy một lần. Mọi kết quả là mô phỏng trong AV-SIM. Trễ actuator là hàng đợi FIFO bọc ngoài simulator (`av_lab/delay.py`), không phải tính năng của AV-SIM gốc.

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | "Bán kính quay ở góc lái tối đa là L/tan(0,55) = 2,8/0,613 ≈ 4,57 m (độ cong 0,219 1/m), nhỏ hơn cung bo 3 m (độ cong 0,333 1/m) nên xe không bám đúng cung bo, nhưng pure pursuit có sẵn với l_d 1 m ở 1,5 m/s cắt nhẹ góc và vẫn qua được. Mình đoán cả 3 bãi đều có đường hợp lệ (không va chạm, tới đích) với làm phồng 2 ô vì khe chắn giữa bãi rộng 5 ô, độ cong lớn nhất khoảng 0,33 1/m (≤ 0,40) và độ dài đường 45-60 m; bám đường tới đích cả 3 bãi, không va chạm." (19:07:24) | 3/3 bãi hợp lệ, tới đích, không va chạm; độ cong lớn nhất 0,333–0,334 1/m; độ dài 32,0–33,7 m | Đúng, trừ độ dài | Độ cong đúng bằng 1/3 m của cung bo. Đường ngắn hơn mình đoán (32–34 m chứ không phải 45–60 m) vì sau khi bỏ điểm thừa, đường đi gần thẳng tới khe chắn rồi vào ô đỗ. |
| A | "Khoảng nhìn trước của pure pursuit là max(4, 0,5 v) = 7,5 / 11,5 / 15 m ở 15 / 23 / 30 m/s, lớn hơn quãng đi trong thời gian trễ v·τ (ở 30 m/s, τ 0,3 s là 9 m) nên pure pursuit chịu trễ tốt: CTE rms chỉ tăng nhẹ và vẫn completed ở mọi tốc độ. Stanley đo sai số tại trục trước cách tâm 1,4 m, nhỏ hơn nhiều so với v·τ (4,5-9 m ở 0,15-0,3 s), nên nó sửa sai số đã cũ và dao động lớn dần: Stanley hỏng trước, ở 30 m/s với trễ 0,2-0,3 s (CTE rms và jerk_max_settled tăng mạnh, có thể off-road). Ở trễ 0, Stanley có CTE rms nhỏ hơn pure pursuit vì pure pursuit cắt cua." (19:07:34) | Stanley hỏng trước: `off_road` ở trễ 0,2 s khi 23 và 30 m/s, ở 0,3 s khi 15 m/s. Pure pursuit vẫn hoàn thành ở 0,2 s mọi tốc độ nhưng `off_road` ở 0,3 s cả 3 tốc độ. Ở trễ 0, pure pursuit có CTE rms 0,002–0,008 m, Stanley 0,057–0,099 m | Đúng một phần | Đúng: Stanley hỏng trước và hỏng ở 23–30 m/s với 0,2 s. Sai: pure pursuit **không** chịu được 0,3 s (hỏng ở cả 3 tốc độ), vì `l_d` tỉ lệ với `v` nên tỉ số `v·τ / l_d = τ / 0,5 s` không đổi theo tốc độ (mục 2). Sai: ở trễ 0, Stanley có CTE rms **lớn hơn** pure pursuit khoảng 12–30 lần. |
| B | "Controller bám bằng Stanley nên ở trễ 0,1 s mọi cặp k_lat × k_soft đều hoàn thành, và CTE rms gần như bằng nhau vì phần lớn CTE đến từ lần đổi làn (d lệch tới 1,85 m so với tâm làn gần nhất trong 4,5 s); tune sẽ chọn k_lat lớn (2,5) với k_soft nhỏ vì sai số bám nhỏ hơn chút. Ở trễ 0,2 s, theo TN A Stanley ở 23 m/s đã mất ổn định (v·τ = 4,6 m lớn hơn chiều dài cơ sở 2,8 m), nên tham số chọn ở 0,1 s sẽ dao động: jerk_max_settled vượt 8 m/s³, có seed off_road; ở 0,3 s hầu hết seed hỏng. k_lat lớn làm tình trạng này tệ hơn vì độ lợi vòng cao hơn." (19:09:02) | Tuning: 9/9 cặp hoàn thành 4/4, CTE rms trung vị 0,242–0,265 m; chọn `k_lat` 2,5, `k_soft` 1,0. Eval: trễ 0 và 0,1 s 4/4, CTE rms 0,243 m; trễ 0,2 và 0,3 s 0/4, `off_road` ở tiến độ 0,079 và 0,057 | Đúng, trừ "có seed" | Đúng hết về tham số chọn và cơ chế. Chỉ sai mức độ: ở 0,2 s **cả 4** seed đều `off_road` rất sớm (sau khoảng 80 m), không phải "có seed". Ý "k_lat lớn làm tệ hơn" chưa kiểm được, vì eval chỉ chạy tham số đã chọn. |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở `δ_max = 0,55 rad`, trục cơ sở 2,8 m: R = L / tan δ = 2,8 / tan(0,55) = 2,8 / 0,6131 = 4,57 m, tức độ cong 0,219 1/m.
- So với bán kính fillet 3 m của `plan_parking` (độ cong 0,333 1/m) và giới hạn 0,40 1/m của bãi đỗ: cung bo 3 m đạt giới hạn kiểm đường (`curvature_ok`) nhưng gắt hơn mức xe quay được (0,219 1/m). Xe không đi đúng cung, mà cắt ra ngoài cung một chút: `max_cte` khi bám đường là 0,34–0,36 m. Lượt bám đường vẫn tới đích vì đường đi cách vật cản ít nhất một ô (làm phồng 2 ô và kiểm thân xe dịch ±0,3 m hai bên).

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---|---|---|
| …9311 | có | 0,334 | 33,72 | có, 22,55 s, `max_cte` 0,342 m |
| …7685 | có | 0,334 | 31,97 | có, 21,35 s, `max_cte` 0,353 m |
| …9479 | có | 0,333 | 32,91 | có, 21,90 s, `max_cte` 0,358 m |

Nhận xét: cả 3/3 bãi đều thành công ở lần làm phồng đầu tiên (2 ô). Độ cong lớn nhất 0,333–0,334 1/m đúng bằng cung bo 3 m, và lớn hơn độ cong xe quay được (0,219 1/m) khoảng 52 %. Nhưng ở 1,5 m/s với `l_d` 1 m, sai lệch bám đường chỉ khoảng 0,35 m, nhỏ hơn biên an toàn.

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m), đường trống (seed quét trễ trong `delay_sweep.seed`; không có xe khác nên seed không ảnh hưởng).

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | ok / 0,0017 | ok / 0,0013 | ok / 0,0014 | off_road / 0,366 |
| pure pursuit | 23 | ok / 0,0047 | ok / 0,0018 | ok / 0,0025 | off_road / 0,479 |
| pure pursuit | 30 | ok / 0,0080 | ok / 0,0028 | ok / 0,0042 | off_road / 0,478 |
| Stanley | 15 | ok / 0,0575 | ok / 0,0574 | ok / 0,0576 | off_road / 0,391 |
| Stanley | 23 | ok / 0,0831 | ok / 0,0831 | off_road / 0,324 | off_road / 0,326 |
| Stanley | 30 | ok / 0,0987 | ok / 0,0987 | off_road / 0,328 | off_road / 0,330 |

- **Luật hỏng trước:** Stanley, ở 23 m/s và 30 m/s với trễ 0,2 s (`completed = False`, `off_road` ở tiến độ 0,469 và 0,443; `jerk_max_settled` 476,7 và 680,1 m/s³). Ở cùng trễ 0,2 s, pure pursuit vẫn hoàn thành với CTE rms 0,0025 m (23 m/s) và 0,0042 m (30 m/s). Ở trễ 0,3 s cả hai luật đều hỏng ở cả 3 tốc độ.
- **Cơ chế.**
  - Quãng xe đi trong thời gian trễ: `v·τ` = 23 × 0,2 = 4,6 m; 30 × 0,2 = 6,0 m; 15 × 0,2 = 3,0 m; 15 × 0,3 = 4,5 m.
  - Khoảng nhìn trước của pure pursuit: `l_d = max(4, 0,5 v)` = 7,5 / 11,5 / 15 m ở 15 / 23 / 30 m/s.
  - Stanley đo sai số ở trục trước, cách tâm xe `L/2` = 1,4 m. Phần lệch hướng `e_ψ` được đưa thẳng vào góc lái với hệ số 1, nên vòng hướng có hằng số thời gian `L / v` = 2,8 / 23 = 0,12 s (0,19 s ở 15 m/s, 0,093 s ở 30 m/s). Khi trễ lớn hơn hằng số thời gian này, tức `v·τ > L` (4,6 m > 2,8 m ở 23 m/s, 0,2 s), lệnh sửa hướng đến muộn hơn lúc hướng đã đổi xong. Xe sửa quá đà và dao động lớn dần. Ở 15 m/s với 0,2 s thì `v·τ` = 3,0 m ≈ `L`: ở ngay ranh giới, nên còn hoàn thành nhưng `jerk_max_settled` tăng từ 1,1 lên 4,6 m/s³. Ở 0,3 s (4,5 m > 2,8 m) thì hỏng.
  - Pure pursuit nhắm điểm cách `l_d` phía trước. Hằng số thời gian của nó cỡ `l_d / v` = 0,5 s ở mọi tốc độ ≥ 8 m/s, vì `l_d = 0,5 v`. Do đó tỉ số `v·τ / l_d = τ / 0,5 s` không phụ thuộc tốc độ: 0,4 ở 0,2 s (còn ổn định), 0,6 ở 0,3 s (mất ổn định, cùng với giới hạn tốc độ đổi góc lái 1,2 rad/s). Điều này giải thích vì sao pure pursuit hỏng đúng ở 0,3 s ở **cả ba** tốc độ.
- **Độ êm:** so bằng `jerk_max_settled` chứ không bằng `jerk_max`. Lý do: khi có trễ, `n = τ/0,05` bước đầu hàng đợi còn rỗng, xe chạy với lệnh 0, rồi lệnh đầu tiên tới như một bước nhảy. Bước nhảy này làm `jerk_max` cả lượt khoảng 36–40 m/s³ với mọi luật, không phản ánh luật lái. Ví dụ ở 23 m/s, trễ 0,1 s: `jerk_max_settled` của pure pursuit 1,2 m/s³, Stanley 1,3 m/s³.

## 3. Controller cao tốc (TN B)

Mỗi lệnh `tune` và `eval` chạy đúng một lần (`runs.csv`), không chạy lại.

- **Tham số chọn trên seed tuning ở trễ 0,1 s:** `k_lat` = 2,5, `k_soft` = 1,0. Lý do (theo `tune.csv`): cả 9 cặp đều hoàn thành 4/4, nên `choose` xếp theo CTE rms trung vị. Cặp (2,5; 1,0) nhỏ nhất với 0,242 m; cặp (0,8; 4,0) lớn nhất với 0,265 m. Chênh lệch chỉ 0,023 m, vì phần lớn CTE đến từ lần đổi làn chứ không từ sai số bám.
- **Seed eval ở trễ 0** (trung vị 4 seed, `eval.quality.medians`):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | có |
| CTE rms (m) | 0,243 (0,2434) | ≤ 0,30 | có |
| `jerk_max_settled` (m/s³) | 6,117 | ≤ 8 | có |
| Gia tốc ngang lớn nhất (m/s²) | 1,067 | ≤ 3,0 | có |
| Thời gian hoàn thành (s) | 51,525 | | |

- **Hành vi:** ngay đầu lượt, controller đổi sang làn phải vì làn đó trống (luật "về làn phải khi trống"). Một lần đổi làn 3,7 m trong 4,5 s đóng góp phần lớn CTE rms (0,243 m). Trên làn phải, `speed_command` của scaffold không cho vượt xe chậm ở làn bên trái (xe cắt làn 17,5 m/s, rồi xe tải đứng yên). Vì vậy xe giảm tốc khi đi ngang hai xe này: thời gian 51,5 s thay vì khoảng 43 s nếu giữ 23 m/s, và khoảng cách nhỏ nhất 1,50 m (đi song song). Seed eval …6037 là ngoại lệ: CTE rms 0,480 m, 70,75 s, khoảng cách nhỏ nhất 1,20 m. Mình đoán lượt này có thêm lần đổi làn (chưa kiểm bằng log). Trung vị 4 seed vẫn đạt ngưỡng.
- **Ở trễ 0,1 / 0,2 / 0,3 s:**
  - 0,1 s: 4/4 hoàn thành, CTE rms trung vị 0,243 m, `jerk_max_settled` 6,2 m/s³.
  - 0,2 s: 0/4, cả 4 seed `off_road` ở tiến độ 0,079 (khoảng 80 m), CTE rms 1,028 m.
  - 0,3 s: 0/4, `off_road` ở tiến độ 0,057, CTE rms 1,004 m.

  Vì sao: controller bám bằng Stanley trên `d` đã lập kế hoạch, với `k_lat` 2,5 lớn hơn mặc định 1,2 của TN A. Theo mục 2, Stanley mất ổn định khi `v·τ > L`: 20–23 m/s × 0,2 s = 4–4,6 m > 2,8 m. Xe hỏng rất sớm vì lần đổi làn đầu tiên tạo sai số hướng lớn ngay lúc trễ đang làm vòng hướng dao động. Tham số tốt nhất ở 0,1 s không còn dùng được ở 0,2 s, vì `tune` chỉ thấy vùng ổn định (0,1 s < `L/v` ≈ 0,12–0,14 s).

## 4. Giới hạn

1. **Chỉ là mô phỏng.** Xe đạp động học không trượt lốp, trạng thái ego biết chính xác, trễ là hàng đợi FIFO thuần (`delay.py`) không có động học của mô-tơ lái. Trên xe thật, trễ thường kèm lọc thông thấp và nhiễu, nên ranh giới `v·τ ≈ L` của Stanley chỉ là bậc độ lớn.
2. **Một seed đường cho TN A.** Không có xe khác nên mọi tốc độ chạy trên cùng một đường cao tốc (cùng các đoạn cong). Lưới trễ thô (0 / 0,1 / 0,2 / 0,3 s): ranh giới thật của Stanley ở 23 m/s nằm đâu đó giữa 0,1 và 0,2 s mà chưa đo được.
3. **Controller phụ thuộc chiến lược làn.** Chất lượng ở trễ 0 (CTE rms 0,243 m) gần như do một lần đổi làn quyết định. Với `t_lc` 4,5 s cố định, mỗi lần đổi làn thêm khoảng 0,24 m vào CTE rms trên một lượt 50 s. Lượt có nhiều lần đổi làn sẽ vượt ngưỡng 0,30 m (seed …6037 có CTE rms 0,480 m), nên kết luận "đạt ngưỡng" chỉ đúng khi số lần đổi làn ít.

Thảo luận diffusion planner: planner học từ dữ liệu vẫn trả về một quỹ đạo, và vẫn phải có controller (Stanley, pure pursuit hay MPC) bám nó qua cùng actuator có trễ. Vì vậy kết luận TN A không đổi: ranh giới ổn định do `v·τ` so với `L` (Stanley) hay `l_d` (pure pursuit) quyết định, không do planner. Một planner tốt hơn chỉ giảm sai số đầu vào (ít đổi làn gắt hơn), không làm vòng điều khiển ổn định hơn khi trễ 0,2 s. Muốn chịu trễ thì phải bù trễ trong controller, như MPC có bù trễ ở mục 5.

## 5. Bonus

Bonus trong nhánh phụ không được tính điểm; ghi lại để đối chiếu.

- **MPC** (cùng đường trống, cùng tốc độ và trễ với mục 2): không bù trễ, MPC hoàn thành ở 0 và 0,1 s (CTE rms 0,011–0,016 m) nhưng `off_road` ở 0,2 và 0,3 s, giống Stanley ở 23–30 m/s. Có bù trễ (`comp_delay = τ`), MPC hoàn thành **mọi** mức trễ ở cả 3 tốc độ, với CTE rms 0,014–0,030 m và `jerk_max_settled` 4,8–12,0 m/s³. Ví dụ ở 30 m/s, trễ 0,3 s: MPC có bù 0,0295 m, trong khi pure pursuit và Stanley đều `off_road`.
- **Safety filter** (eval, cùng tham số): ở trễ 0 / 0,1 / 0,2 / 0,3 s hoàn thành 4/4 ở mọi mức. Không có filter thì chỉ 4/4 / 4/4 / 0/4 / 0/4. CTE rms trung vị 0,243 / 0,243 / 0,261 / 0,414 m. Cái giá phải trả là độ êm: `jerk_max_settled` trung vị khoảng 69 m/s³ (so với 6,1 m/s³ khi không có filter ở trễ 0), do các lần phanh TTC đổi gia tốc đột ngột (0–5 bước phanh mỗi lượt, theo `filter_brake_steps`). Gia tốc ngang lớn nhất tăng lên 3,2–3,3 m/s² ở trễ 0,2–0,3 s, vì filter kẹp góc lái ở 676–871 bước.
- **Mức thử thách:** không chạy, vì chưa có mã eval của Key Coach.

## So sánh hai nhánh: sai số bám đường theo điều kiện chạy

Điều kiện: Robot dùng TN B, `v_ref` 0,6 m/s, bám tâm hành lang, seed tuning, `W` = 1,0 m. AV dùng TN A, đường trống, 23 m/s.

- **Robot (khoảng nhìn trước và bề rộng):** CTE rms trung vị tăng **liên tục** theo `l_d`: 0,013 m (`l_d` 0,2 m), 0,050 m (0,6 m), 0,080 m (0,8 m), 0,105 m (1,0 m). Đây là sai số cắt góc tỉ lệ với `l_d`. Robot va chạm khi phần cắt góc vượt phần trống `W/2 − R`, nên ranh giới là `l_d ≲ W − 0,2 m` (`W` = 1,0 m: 5/5 tới `l_d` 0,8 m, còn 2/5 ở 1,0 m).
- **AV (trễ):** CTE rms gần như **không đổi** cho tới một ngưỡng rồi sụp. Pure pursuit: 0,0047 / 0,0018 / 0,0025 m ở 0 / 0,1 / 0,2 s, rồi `off_road` ở 0,3 s (0,479 m). Stanley: 0,0831 m ở 0 và 0,1 s, rồi `off_road` ở 0,2 s (0,324 m).
- **Kết luận:** ở Robot, CTE là sai số hình học tăng dần theo một tham số của controller (`l_d`), và hỏng khi nó vượt một khoảng không gian (`W`). Ở AV, CTE là hệ quả của độ ổn định vòng kín: trễ gần như không làm tăng CTE cho tới khi `v·τ` vượt một độ dài đặc trưng của luật lái (`L` = 2,8 m với Stanley, khoảng 0,6·`l_d` với pure pursuit), sau đó dao động lớn dần và xe ra khỏi đường. Cả hai trường hợp đều cho thấy một độ dài của luật lái (`l_d` ở Robot, `L` hoặc `l_d` ở AV) so với một độ dài của điều kiện chạy (`W` ở Robot, `v·τ` ở AV) quyết định ranh giới thành công.
