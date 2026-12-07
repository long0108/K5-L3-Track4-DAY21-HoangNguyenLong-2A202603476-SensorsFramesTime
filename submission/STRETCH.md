# Báo cáo phần Stretch (ST1, ST2 & ST3)

## ST1 · nuScenes-mini (+5)

- **Phương pháp:** Chọn 10 sample trên `v1.0-mini`, chiếu điểm `LIDAR_TOP` lên `CAM_FRONT` theo 2 cách: (a) bỏ qua chênh lệch ego-pose giữa `t_lidar` và `t_cam`; (b) đưa điểm qua `{W}` tại `ep_lidar` rồi về `{B}` tại `ep_cam` trước khi chiếu. Đo trung vị độ chênh pixel giữa (a) và (b) và vẽ theo tốc độ xe.
- **Kết quả (`results/stretch_ST1.json`, `results/fig_stretch_ST1.png`):**
  - Khoảng tốc độ xe: `0.00–14.92` m/s (`dt` giữa camera và LiDAR khoảng `-34.4` đến `-37.7` ms); trung vị độ chênh pixel: `0.03 px` khi đứng yên, `9.35–15.87 px` khi chạy thẳng `7.43–14.92 m/s`, và lên tới `19.94 px` khi vào cua ở `3.67 m/s`.
  - Nhận xét: xe chạy càng nhanh hoặc đang quay (yaw rate lớn) thì độ chênh pixel giữa (a) và (b) càng lớn rõ rệt.

## ST2 · Ước lượng τ bằng cross-correlation không dùng camera (+5)

- **Phương pháp:** Lấy các điểm tường (`label == 0`) trong vùng đoạn `S3` (có đệm 1 s hai đầu để bắt được bước chuyển tốc độ quay), fit đường thẳng PCA để suy ra góc tường theo từng vòng quét LiDAR, lấy đạo hàm theo thời gian để thu `omega_lidar`. Sau đó quét $\tau \in [-50, 250]\text{ ms}$ (bước $0.25\text{ ms}$) để cực tiểu RMSE giữa `omega_lidar` và `omega_odom(t - τ)`.
- **Kết quả (`results/stretch_ST2.json`, `results/fig_stretch_ST2.png`):**
  - `tau_xcorr_ms`: `80.0` ms (`min_yaw_rate_rmse = 0.082 rad/s`)
  - `tau_cp5_ms`: `86.0` ms
  - Chênh lệch: `-6.0` ms (do `omega_lidar` lấy sai phân hữu hạn giữa các vòng quét 10 Hz nên bị lượng tử hoá thô hơn phép khớp từng điểm ở CP5).
- **Vì sao cách này chỉ dùng được khi robot quay:** Khi robot đứng yên hoặc chạy thẳng thuần tịnh tiến, tốc độ quay $\omega(t) \equiv 0$ trên cả odom lẫn LiDAR, nên mọi độ dịch thời gian $\tau$ đều cho hai chuỗi bằng 0 khớp nhau như nhau và không thể xác định được $\tau$.

## ST3 · RMS tái chiếu thấp chưa chắc calibration đúng (+3)

- **Phương pháp:** Mô phỏng 10 góc chụp bàn cờ $8 \times 6$ trên camera $1280 \times 720$ ($f_{\text{true}} = 800\text{ px}$, nhiễu pixel $\sigma = 0.3\text{ px}$) theo 2 kịch bản: bàn cờ chỉ nằm ở vùng giữa ảnh và bàn cờ phủ đều cả ảnh kèm góc nghiêng lớn. Tối ưu đồng thời $(f_x, f_y)$ và pose từng góc chụp bằng Gauss-Newton.
- **Kết quả (`results/stretch_ST3.json`, `results/fig_stretch_ST3.png`):**
  - **Chỉ ở giữa ảnh (`center_only`):** `rms_px` = `0.288` px, `fx_est_px` = `859.61` px, sai số $f$ = `59.61` px (`7.45%`)
  - **Phủ đều cả ảnh (`full_coverage`):** `rms_px` = `0.295` px, `fx_est_px` = `798.93` px, sai số $f$ = `1.07` px (`0.13%`)
- **Giải thích:** Khi bàn cờ chỉ nằm ở vùng giữa ảnh với góc nghiêng nhỏ, tiêu cự $f$ và khoảng cách $Z$ bị cặp chặt với nhau ($u - c_x \approx f \cdot X / Z$). Sai số ở $f$ được bù gần hết bằng cách dịch $t_z$ của bàn cờ nên RMS tái chiếu vẫn rất thấp (~0.3 px bằng mức nhiễu) dù $f$ ước lượng sai nhiều. Khi bàn cờ phủ rộng tới mép ảnh và nghiêng lớn, hiệu ứng phối cảnh tách được $f$ khỏi $Z$.
