# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Antigravity (Gemini) | Gợi ý hoàn thiện các hàm TODO trong `starter/*.py`, giải thích quy ước hệ toạ độ và tổng hợp số liệu từ `results/` vào báo cáo | Cần tự đối chiếu lại công thức `world_shift` và dấu góc `theta` theo `docs/FRAMES.md`; kiểm chứng toàn bộ bằng `pytest`, `run.py all` và `evaluate.py` (70.0/70.0) |

Nếu không dùng AI, ghi "không dùng" trong bảng. Mô tả một kết quả bạn tự kiểm chứng và cách kiểm tra.

## Việc tốn nhiều thời gian nhất

Rà soát quy ước trục giữa hệ optical `{C}` và body `{B}`, kiểm tra thứ tự nhân ma trận biến đổi `T_a_b` để tìm và sửa 4 lỗi cài sẵn B1–B4, cũng như kiểm tra dấu khi bù độ trễ $\tau$ giữa `t_point` và `t_cam`.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra đồng bộ thời gian phần cứng giữa các cảm biến (PTP/PPS hoặc trigger giữa LiDAR và camera) và đo lại extrinsics ngay sau khi lắp gá vì chỉ một độ lệch góc nhỏ hoặc trễ vài chục ms đã làm điểm LiDAR lệch hàng chục pixel khi robot quay.
