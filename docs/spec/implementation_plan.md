# Kế hoạch triển khai uav-odometry (M0 → M5)

Bản rút gọn của "Bản chỉ đạo triển khai & vận hành Agent" (chủ dự án duyệt 2026-12-05). Quy tắc
agent ở `AGENTS.md` và `.agents/`; kiến trúc ở `architecture_rev126.md` (M1–M16). Điểm chưa thống
nhất giữa bản chỉ đạo và rev 126 đã chốt ở `docs/adr/ADR-0001-*` (Accepted).

## 0. Ghi chú triển khai kèm rev 126
1. Vòng RAM Tầng 2 (M16) lưu checkpoint mỗi 5 s: (x̂, P 27×27, F, L6, s_k), vòng OOSM T_rep và prior
   các scan đang chờ ACK (~0.75 MB/mốc, nội dung đầy đủ ở M16).
2. (Đã đưa vào M10.) Khi khoá ENU, chỉnh p̂_f giữ vị trí anten (p̂ + R̂ℓ_g), đồng nhất với nhánh
   khởi tạo.
3. Hai việc nền đầu M0: đọc mã PX4 1.18 chốt tên trường dấu thời gian của `sensor_gps` (M13);
   lập manifest `tuning_set.yaml` / `heldout_set.yaml` trước buổi ghi dữ liệu đầu tiên.

## 1. Thông số hạ tầng (đã chốt 2026-12-05)
| Mục | Giá trị |
|---|---|
| Repo | `TanDatEmb/uav-odometry` (public) |
| CI | GitHub Actions miễn phí; nếu bị chặn do billing thì không chặn dự án, chạy `ci/run_l0.sh` cục bộ |
| PX4 tham chiếu | fork `TanDatEmb/PX4-Autopilot`, nhánh `uav-odometry/release-1.18` (tạo từ `release/1.18` @ 226db56) |
| Agent | Nguồn ở `AGENTS.md` + `.agents/{rules,skills}`; `CLAUDE.md` trỏ `@AGENTS.md`; `.claude/skills` là symlink |
| Review bot | Như collision-prevention: Codex review trên mỗi PR hoặc khi được tag; Rule Bot tự động trên CI |

## 2. Work package M0 (mỗi WP ≤ 3 ngày, một PR)
| WP | Nội dung | Spec | Phải trượt |
|---|---|---|---|
| WP-M0-01 | Repo, AGENTS.md, rules, skills, CI L0, Rule Bot | L0, F8, F11 | `#include <rclcpp/...>` trong `odom_core`; sửa ICD thiếu ADR |
| WP-M0-02 | Đọc PX4 1.18: trường thời gian `sensor_gps`, `px4_config/1.18/` | M13, M14, F3, F12 | `EKF2_HGT_REF=EV` hoặc `EKF2_EV_DELAY≠0` chặn arm |
| WP-M0-03 | Kiểu khung/thời gian, Result, ICD structs, SPSC, SeqLock, PerfCounter, gen_params | M1, M2, M15, F1, F8, F10 | trừ `Px4TimeNs - PtpTimeNs` không biên dịch; `new` trong vòng nóng trượt test |
| WP-M0-04 | `livox_driver` (SDK2 68ae1e1d, PTP, XYZ + cầu, g → m/s² một lần) | L0, ICD, F2, S22 | gói không PTP bị loại; gia tốc theo g bị chặn |
| WP-M0-05 | Kiểm tách OctVox/HKNN không ROS; toạ độ double/khối; đo kích thước bản đồ | L5, M1, D-b, F10 | sai số > 1 mm ở 20 km |
| WP-M0-06 | scoring (khớp evo ≤ 1 mm), extrinsic_check, timesync_check | N7 | tiêm sai vượt ngưỡng phải báo TRƯỢT |
| WP-M0-07 | FlightRecorder M16 (Tầng 1–3, checkpoint 5 s), log_analyzer | M16, F16 | Boot Header hỏng bị từ chối; `kill -9` file trước mốc mở được |
| WP-M0-08 | Lọc thân máy theo bán kính khung (ADR-0007) | M4, M5, F5 | bán kính thiếu so với khung phải TRƯỢT |
| WP-M0-09 | odom_sim: ENV-A…H, Mid-360S có offset_time, fault_injector, harness, core_sim | N7, F15 | harness bắt được tiến trình chồng |
| WP-M0-10 | Manifest tuning/held-out, tổng nghiệm thu Cổng Bậc 2, tag `m0.0` | M15, D-e | — |
| WP-M0-11 | Quy trình SE tinh gọn (SEMP, Gap Analysis, `registers.yaml`, CI guard, ESER-002) | ESER-002, SEMP | Đóng finding/chấp nhận rủi ro thiếu bằng chứng hoặc vượt ngân sách phải báo TRƯỢT |
| WP-M0-12 | odom_sim: quỹ đạo thật; IMU, GNSS, baro, từ kế, OF, range cho core_sim; nhiễu LiDAR (issue `#39`) | N7 | thống kê đo từ log lệch quá 10 % cấu hình; mất mẫu tiêm vào không được thành INVALID |
| WP-M0-13 | PX4 ghim bằng submodule `third_party/PX4-Autopilot`, `make sitl` | §1 PX4 tham chiếu | máy sai phiên bản phải bị từ chối |
| WP-M0-14 | Ghi và kiểm Mid-360S thật trên bàn (không khung, không FC) | D-c, F14 | mất mẫu IMU, thời gian lùi, driver đếm mất gói phải TRƯỢT |
| WP-M0-15 | livox_driver đọc nhiệt độ, trạng thái, mã HMS; IDLE khi tắt; sửa sập `host_ip` (issue `#56`) | HAZ-06, ASM-08 | mã nhiệt mức lỗi trở lên báo ERROR, mức cảnh báo báo WARN; câu trả lời hỏng phải bị bỏ |

> **Pilot áp dụng & cổng mở M1 (ESER-002):** `WP-M0-05` (OctVox/HKNN, thử được ngay trên máy dev) là WP thí điểm quy trình mới (kiểm chứng ngân sách sai số `ASM-03`, `BDG-04` và độ chụm bộ nhớ trước M1). Trước khi mở M1 phải chốt kiến trúc Navigation Integrity (`#16`), đóng `BDG-01`/`BDG-02` (`#14`), tách `S24`/`T_fail` (`#13`), và duy trì Hazard Register bay R&D (`HAZ-01..04`). Các phép thử cần phần cứng bay thật / Orin NX HIL gắn ở cổng M5.

## 3. M1 → M5 (mở sau Cổng Bậc 2)
- M1 lõi LIO: math + FilterState + EsikfEstimator; ScanPreprocessor (lọc thân máy) + ScanUndistort;
  ScanRegistration + DegeneracyAnalyzer; LocalMap + M8 + LockstepRunner + CI L1.
- M2 giao diện PX4: FrameTracker (M10), đồng bộ setpoint (M14), odom_ros, `c_body`/`r_body` thật, tag 𝒢 và bản ghi khi cánh quay (ASM-07).
- M3 đa nguồn: GnssModel, Baro/Mag/OF/Range, O6, FFT rung.
- M4 mất/có lại LiDAR: LidarMode (M11), nhân bản 27×27 (M12), đứt UDP, FAIL khi mất cả LiDAR + GNSS + OF (ADR-0001).
- M5 bền vững: OosmBuffer, Watchdog, TSD, τ_LI; health 1 Hz xuống GCS; chốt TREO trên tuning_set,
  đánh giá trên held-out; HIL; mở Bậc 3.

## 4. Đánh giá kỹ thuật liên tục & CI
- **4 lớp review kỹ thuật (ESER-002 §12):** (1) Mỗi PR/WP (Rule Bot, L0/L1, Codex, SE Impact); (2) Technical Health Review sau mỗi 3–5 WP (ngân sách, giả định, rủi ro); (3) Independent System Review tại cổng mỗi mốc M0–M5; (4) Review theo sự kiện / Post-Test / Post-Flight khi giả định bị bác bỏ, ngân sách vượt, hoặc xuất hiện lỗi lọt kiểm chứng.
- **CI tự động:** L0 mỗi PR (≤ 10 phút), L1 mỗi PR (≤ 15 phút), L2 hàng đêm hoặc nhãn `ci:l2-sitl`, L3 trước tag mốc. Chi tiết ở `AGENTS.md` mục CI.
