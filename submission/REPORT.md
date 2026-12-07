# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Do sai số lắp đặt (extrinsics) giữa LiDAR và camera: góc gắn hoặc vị trí lệch so với file calib ban đầu. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Do lệch thời gian (timestamp) giữa lúc LiDAR đo thực tế và lúc camera chụp, nên robot đã di chuyển một đoạn giữa hai mốc. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến (dịch ngang): vật càng gần thì lệch pixel càng lớn (tỉ lệ nghịch với Z); còn lệch xoay gần như không đổi theo khoảng cách. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch do trễ thời gian: robot chạy càng nhanh thì quãng đường trôi trong khoảng trễ τ càng lớn, độ lệch tăng tỉ lệ với vận tốc. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 (quay tại chỗ 90°/s), vì góc quay đổi nhanh làm vị trí chiếu ngang trên ảnh lệch rất mạnh ngay cả khi τ nhỏ. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder, vì giữ GNSS cuối bị sai cả quãng đường, IMU tích phân hai lần nên trôi theo t², còn encoder chỉ tích phân vận tốc nên ít trôi hơn. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30.00 | (12.807 s, 0.067 s); (13.407 s, 0.067 s) | — |
| LiDAR | 10.00 | không có | 75.02 |
| odom | 100.00 | không có | 9.85 |
| GNSS | 10.00 | (11.950 s, 3.100 s) | 2051.81 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 28.93, encoder 0.57, giữ mẫu GNSS cuối 45.00.

Vì sao sai số vị trí của IMU tăng theo t²: gia tốc kế có bias hằng b_a; tích phân lần 1 cho sai số vận tốc b_a·t, tích phân lần 2 cho sai số vị trí ½·b_a·t².

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 14.24 px (RMS) | Sai số lắp đặt extrinsics (θ, d) trong T_B_L | Fit du = a + b/Z trên S0 (`fig_cp4_du_vs_Z.png`): cọc gần Z = 5.68 m lệch 11.59 px, cọc xa Z = 29.63 m lệch 15.50 px (hằng số a ứng với θ, phần 1/Z ứng với d) | θ = 1.171°, d = -4.34 cm; RMS tái chiếu trước/sau khi sửa: 14.24 / 0.082 px | Cập nhật T_B_L = make_T(rot_z(θ) @ R_cũ, t_cũ + (0, d, 0)), giữ nguyên T_B_C | File calib (`calib_corrected.json`, trường `T_B_L`). Kiểm lại sau va chạm: chạy S0 đứng yên, nếu RMS > 1 px thì chạy lại `refine_extrinsics` |
| Khi chạy: lệch 0.129 m ở S1 | Độ trễ timestamp LiDAR τ (`t_point = scan_stamp - τ + t_rel`) | So độ dịch theo vận tốc (S1 1.5 m/s vs S2 0.75 m/s) và đường cost τ giữa S0 (phẳng ~0.89 px) với S3 (đáy nhọn giảm từ 141.48 px xuống 1.14 px, `fig_cp5_cost.png`) | τ = 86.0 ms; độ dịch ở S1/S2 = 0.129 / 0.062 m (tỉ lệ 2.07) | Trừ τ khỏi `scan_stamp` và nội suy pose đưa điểm từ `t_point` về `t_cam` | Driver gắn timestamp LiDAR và bước nội suy pose trong pipeline |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Phép chiếu chỉ phụ thuộc vào biến đổi tương đối ᶜT_L = (ᴮT_C)⁻¹ · ᴮT_L; nếu cả LiDAR và camera cùng lệch một lượng như nhau so với {B} thì ᶜT_L không đổi.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Dẫn đường `curves.S0`–`curves.S3` trong `results/cp5_time.json` và hình cost. Ở S0 robot đứng yên nên pose không đổi, `curves.S0` phẳng quanh 0.86–0.97 px. Ở S2 chạy thẳng chậm (0.75 m/s) nên góc nhìn đổi ít, đáy thoải. Ở S3 quay tại chỗ 90°/s nên yaw đổi nhanh, sai lệch tăng vọt tới 141.48 px tại τ = 0 và tạo đáy nhọn rõ tại τ = 86.0 ms (1.14 px).
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? Log đứng yên chỉ tìm được extrinsics ᶜT_L (θ, d), không tìm được τ. Sau va chạm cần log có cả đứng yên (tách extrinsics), chạy thẳng (kiểm tra độ dịch theo vận tốc) và quay tại chỗ (chốt τ chính xác).
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 77.25 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là -8.75 ms. Giải thích kết quả: khi chưa sửa extrinsics, thuật toán ước lượng τ cố dịch thời gian để bù cho sai số góc/vị trí tĩnh (nhất là trên đoạn quay S3), làm τ bị lệch đi 8.75 ms.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1` fail: kết quả chuẩn hoá sai trên ảnh 1280×720 | Hoán đổi `K[1, 2]` và `K[0, 2]` khi trừ tâm ảnh (cx, cy) | Dùng `K[0, 2]` cho u và `K[1, 2]` cho v |
| B2 `frames.chain` | `test_chain_order_b2` fail: `chain(A, B)` không bằng `A @ B` | Nhân ma trận ngược thứ tự (`out = T @ out`) | Sửa thành `out = out @ T` |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` fail: sai dấu trục y_B và det = -1 | Hàng 2 ghi `[1.0, 0.0, 0.0]` thay vì `[-1.0, 0.0, 0.0]` (`y_B = -x_C`) | Đổi hàng 2 thành `[-1.0, 0.0, 0.0]` |
| B4 `timing.camera_time` | `test_camera_time_b4` fail: trả về `t_recv` ([1.03, 2.03]) thay vì `t_meas` ([1.0, 2.0]) | Hàm trả về `cam["t_recv"]` bị trễ truyền 30 ms | Trả về `cam["t_meas"]` |

## 6. Đối chiếu dự đoán

Cả 6 dự đoán ở mục 1 đều khớp với kết quả đo được: (1) Đứng yên lệch 14.24 px do extrinsics (θ = 1.171°, d = -4.34 cm); (2) Chạy lệch thêm do trễ τ = 86.0 ms; (3) Lệch tịnh tiến đổi theo 1/Z, lệch xoay không đổi; (4) Độ dịch tỉ lệ thuận với vận tốc (`dx_S1/dx_S2 = 0.129/0.062 = 2.07`, gần bằng tỉ lệ tốc độ 2.0); (5) S3 cho đáy cost nhọn nhất (từ 141.48 px xuống 1.14 px); (6) Sau 30 s mất GNSS, encoder sai ít nhất (0.57 m), IMU trôi 28.93 m, giữ GNSS cuối sai 45.00 m.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0.140 / 0.016 m (`results/cp5_deskew.json`).

Deskew sửa được gì, không sửa được gì: Deskew sửa được méo hình học của đám mây điểm trong một vòng quét (100 ms) do robot chuyển động khi đang quét, bằng cách đưa từng điểm về cùng pose tại đầu vòng t0. Deskew không sửa được sai số extrinsics tĩnh (θ, d) hay sai số nếu τ ước lượng bị sai.

## 8. Giới hạn

Log mô phỏng dùng odometry gần như chuẩn (nhiễu rất nhỏ), cọc đã phân đoạn nhãn sẵn, camera không méo ống kính (dist = 0) và độ trễ τ là hằng số. Trên robot thật, odometry có thể trượt bánh và trôi, dữ liệu LiDAR/camera có nhiễu và che khuất, ống kính có biến dạng, và độ trễ truyền có jitter chứ không cố định.
