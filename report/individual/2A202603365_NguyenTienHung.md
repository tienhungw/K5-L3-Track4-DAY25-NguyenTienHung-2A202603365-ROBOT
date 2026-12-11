# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Nguyễn Tiến Hưng
- MSSV: 2A202603365
- Nhánh chính: Robot
- Repo: chờ đổi tên repo cá nhân trên GitHub

Mọi số liệu lấy từ `src/robot/results.json` và `src/robot/results/*.csv`; mô phỏng numpy 2D, `v_ref = 0,6 m/s`. Seed cá nhân được sinh từ MSSV.

## 0. Dự đoán và kết quả

| TN | Dự đoán | Kết quả đo | Đánh giá |
|---|---|---|---|
| A | A* làm mượt, `l_d=0,6 m` sẽ dẫn đầu vì giảm góc gãy. | Tuning chọn `astar_smooth`, `l_d=0,3 m`; eval đạt 5/5, thời gian TB 13,16 s, CTE rms trung vị 0,027 m. | Sai một phần: chọn đúng planner, nhưng look-ahead 0,3 m tốt hơn 0,6 m (chỉ 3/5 lượt tới đích ở tuning). |
| B | Look-ahead an toàn tăng theo bề rộng hành lang. | Lựa chọn từ tuning tăng từ 0,4 m khi W=0,6 m đến 1,2 m khi W=1,4–1,6 m; eval đạt 5/5 ở mọi bề rộng. | Đúng về xu hướng; ở W=1,6 m bộ chọn vẫn giữ 1,2 m do ưu tiên thời gian. |

## 1. Tay máy và lưới chiếm chỗ

- IK→FK: 117/200 điểm đạt trong tầm, đúng với 117 điểm dự kiến; sai số FK lớn nhất `3,78e-16 m`.
- Điểm `(0,5; 0,2)`: có hai nghiệm khuỷu tay, với `q2 = ±acos((x²+y²-l1²-l2²)/(2l1l2))`; đổi dấu `q2` cho hai tư thế khác nhau.
- Với độ phân giải 0,05 m và bán kính làm phồng 0,25 m, bán kính là 5 ô và một vật cản dạng điểm tạo 81 ô (`di²+dj² ≤ 25`). Làm phồng bằng bán kính robot cho phép planner xem tâm robot như một điểm; sai số lưới và động học vẫn còn.

## 2. TN A · Planner × look-ahead

Chọn trên 5 seed tuning; cấu hình eval giữ nguyên, chạy trên 5 seed eval.

| Planner | Look-ahead | Tới đích eval | Thời gian TB | CTE rms trung vị | Khoảng hở nhỏ nhất | Planner |
|---|---:|---:|---:|---:|---:|---:|
| A* + làm mượt | 0,3 m | 5/5 | 13,16 s | 0,027 m | 0,048 m | 130,8 ms |

Trên tuning, A* làm mượt ở `l_d=0,3 m` đạt 5/5 (12,28 s trung bình), còn cùng planner ở `l_d=0,6 m` đạt 3/5. Làm mượt giảm độ cong lớn nhất trung vị từ 15,54 xuống 8,18 1/m, nhưng thời gian lập kế hoạch tăng từ 24,4 lên 73,6 ms. RRT* thô ở `l_d=0,3 m` cũng đạt 5/5 nhưng mất 1190,6 ms để lập kế hoạch. Khoảng hở eval tối thiểu của cấu hình chọn là 0,048 m.

## 3. TN B · Look-ahead × bề rộng hành lang

| W (m) | Look-ahead chọn (m) | Eval tới đích | Thời gian TB (s) | CTE rms trung vị (m) |
|---:|---:|---:|---:|---:|
| 0,6 | 0,4 | 5/5 | 19,51 | 0,029 |
| 0,8 | 0,6 | 5/5 | 19,26 | 0,052 |
| 1,0 | 0,8 | 5/5 | 19,10 | 0,085 |
| 1,2 | 1,0 | 5/5 | 18,90 | 0,119 |
| 1,4 | 1,2 | 5/5 | 18,79 | 0,152 |
| 1,6 | 1,2 | 5/5 | 18,79 | 0,152 |

Tại W=0,6 m, `l_d=0,6 m` va chạm 5/5 trong tuning, trong khi `l_d=0,4 m` đạt 5/5; tại W=1,4 m, look-ahead 1,2 m vẫn đạt 5/5. Nhìn xa làm đường bám cắt góc, nên hành lang rộng hơn cho phép look-ahead dài hơn. Quy tắc chọn ưu tiên tỷ lệ tới đích rồi thời gian, không tối ưu CTE. Ranh giới không phải hàm tuyến tính chính xác do vị trí góc, trạng thái ban đầu và lấy mẫu. Có thể kiểm tra thêm với nhiều seed và hình học góc cua khác, vẫn chọn trên tuning rồi đánh giá trên seed riêng.

## 4. Giới hạn và thảo luận diffusion planner

1. Đây là robot vi sai mô phỏng 2D; kết quả không đại diện cho robot thật.
2. Lưới 0,05 m và kiểm tra tiếp xúc rời rạc có thể bỏ qua chi tiết dưới độ phân giải.
3. RRT* có thời gian lập kế hoạch cao hơn đáng kể trong thí nghiệm này.

Diffusion planner vẫn cần đưa ra quỹ đạo controller bám được. Nếu đầu ra mượt hơn đường A*, nó có thể giảm độ cong và cải thiện TN A; look-ahead vẫn phải phù hợp với bề rộng hành lang như TN B. Cần đo lại trên cùng seed, tốc độ và tiêu chí va chạm để kiểm tra.

## Ghi nhận hỗ trợ

OpenAI Codex hỗ trợ đọc yêu cầu, triển khai TODO, phân tích lỗi và soạn báo cáo. Số liệu trong báo cáo lấy từ kết quả mô phỏng sinh bằng MSSV 2A202603365.

---

# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: Nguyễn Tiến Hưng
- MSSV: 2A202603365
- Nhánh chính: AV
- Repo: chờ đổi tên repo cá nhân trên GitHub

Số liệu lấy từ `src/av/results.json` và `src/av/results/*.csv`; mọi kết quả là mô phỏng AI20K-AV-SIM. Seed được sinh theo MSSV.

## 0. Dự đoán và kết quả

| TN | Dự đoán | Kết quả | Đánh giá |
|---|---|---|---|
| C | Ít nhất 2/3 bãi đỗ có đường hợp lệ và tới đích. | 2/3 thành công; seed thứ hai không tới đích. | Đúng số lượt, nhưng một đường có độ cong vượt khả năng bám. |
| A | Pure pursuit bám được ở tốc độ cao và trễ vừa; trễ lớn làm hai luật mất bám. | Pure pursuit hoàn tất đến 0,2 s ở cả ba tốc độ, nhưng ra đường ở 0,3 s. Stanley ra đường từ 0,2 s ở 23 và 30 m/s. | Đúng hướng tổng thể; tốc độ và trễ cùng làm giảm ổn định. |
| B | Gain ngang lớn hơn hạ CTE, nhưng trễ làm giảm hoàn thành. | Chọn `k_lat=2,5`, `k_soft=1,0`; eval hoàn thành 4/4 ở trễ 0 và 0,1 s, 0/4 ở 0,2 và 0,3 s. | Đúng. |

## 1. Động học và đỗ xe · TN C

Bán kính quay tại `δ=0,55 rad` là `R=L/tan(δ)=2,8/tan(0,55)=4,64 m`, độ cong xấp xỉ 0,216 1/m. Cung bo mặc định 3 m tương ứng 0,333 1/m, dưới giới hạn 0,40 1/m; đường thực tế còn phụ thuộc các đoạn nối và chướng ngại.

| Seed | Đường hợp lệ | Độ cong lớn nhất (1/m) | Dài (m) | Tới đích, không va chạm |
|---:|---|---:|---:|---|
| 5381221277192793398 | Có | 0,272 | 37,8 | Có |
| 14934294686664449010 | Có | 0,575 | 45,1 | Không |
| 4100682502910861781 | Có | 0,334 | 35,5 | Có |

Hai trong ba lượt tới đích. Lượt thất bại có độ cong 0,575 1/m, vượt mức 0,40; xe không theo được hình học đường dù planner trả về đường hợp lệ.

## 2. TN A · Trễ actuator

Bảng ghi completed/CTE rms (m), đường trống, seed tuning đầu tiên.

| Luật | Tốc độ | 0 s | 0,1 s | 0,2 s | 0,3 s |
|---|---:|---:|---:|---:|---:|
| Pure pursuit | 15 m/s | Có / 0,015 | Có / 0,015 | Có / 0,015 | Hỏng / 0,378 |
| Pure pursuit | 23 m/s | Có / 0,023 | Có / 0,023 | Có / 0,023 | Hỏng / 0,443 |
| Pure pursuit | 30 m/s | Có / 0,029 | Có / 0,027 | Có / 0,027 | Hỏng / 0,518 |
| Stanley | 15 m/s | Có / 0,048 | Có / 0,048 | Có / 0,048 | Hỏng / 0,297 |
| Stanley | 23 m/s | Có / 0,069 | Có / 0,069 | Hỏng / 0,383 | Hỏng / 0,318 |
| Stanley | 30 m/s | Có / 0,082 | Có / 0,082 | Hỏng / 0,367 | Hỏng / 0,331 |

Ở 23 m/s và trễ 0,2 s, pure pursuit hoàn tất với CTE rms 0,027 m; Stanley ra đường với CTE rms 0,383 m. Quãng xe đi trong thời gian trễ là `vτ=23×0,2=4,6 m`. Pure pursuit nhìn trước `max(4,0,5v)=11,5 m`, còn Stanley đo sai số ở trục trước. Trễ tiêu thụ một phần khoảng nhìn trước và làm sai số tăng. Dùng `jerk_max_settled` để so độ êm vì `jerk_max` có xung khi khởi động hàng đợi trễ.

## 3. TN B · Controller cao tốc

Chọn trên bốn seed tuning ở trễ 0,1 s: `k_lat=2,5`, `k_soft=1,0`; CTE rms trung vị 0,328 m, thấp nhất trong lưới, và hoàn thành 4/4.

| Metric eval ở trễ 0 | Đo | Ngưỡng |
|---|---:|---:|
| Hoàn thành | 4/4 | 4/4 |
| CTE rms | 0,251 m | ≤0,30 m |
| `jerk_max_settled` | 6,10 m/s³ | ≤8 |
| Gia tốc ngang lớn nhất | 1,00 m/s² | ≤3,0 |
| Thời gian hoàn thành trung vị | 51,55 s | — |

| Trễ | Hoàn thành | CTE rms trung vị (m) | Jerk ổn định lớn nhất trung vị (m/s³) |
|---:|---:|---:|---:|
| 0,0 s | 4/4 | 0,251 | 6,1 |
| 0,1 s | 4/4 | 0,250 | 6,1 |
| 0,2 s | 0/4 | 1,019 | 250,6 |
| 0,3 s | 0/4 | 0,787 | 261,0 |

Trễ 0,2–0,3 s khiến các seed eval không hoàn thành; CTE và jerk tăng mạnh. Điều này phù hợp với quãng phản ứng tăng theo `vτ` và giới hạn đổi hướng của xe. Kết quả phản ánh mô phỏng cùng bộ seed này.

## 4. Giới hạn và thảo luận diffusion planner

1. Kinematic bicycle không mô hình hóa đầy đủ lốp, ma sát và tải trọng xe thật.
2. Kết luận về trễ dựa trên ba tốc độ, bốn mức trễ và một seed tuning cho TN A.
3. Controller dùng nhận thức và kịch bản mô phỏng đã cho; giao thông thật có nhiễu và hành vi khác.

Diffusion planner có thể sinh quỹ đạo mục tiêu khác, nhưng controller vẫn phải theo được quỹ đạo dưới độ trễ và ràng buộc xe. Vì vậy kết quả TN A về trễ actuator vẫn liên quan; TN B có thể thay đổi nếu độ cong và khoảng cách đổi làn thay đổi. Cần đánh giá lại trên cùng seed, tốc độ và độ trễ.

## Ghi nhận hỗ trợ

OpenAI Codex hỗ trợ đọc yêu cầu, triển khai TODO, phân tích lỗi và soạn báo cáo. Số liệu lấy từ kết quả mô phỏng sinh theo MSSV 2A202603365.
