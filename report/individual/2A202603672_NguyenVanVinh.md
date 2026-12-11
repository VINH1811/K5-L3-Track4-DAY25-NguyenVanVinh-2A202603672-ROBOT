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
