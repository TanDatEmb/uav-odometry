# Hồ sơ kiến trúc LIO, dự án và kiểm chứng — điều kiện trước khi viết code

> **Nguồn chân lý.** Xuất từ Claude Doc "Hồ sơ kiến trúc LIO" rev 126 ngày 2026-12-05. Từ commit này, file này là bản gốc: mọi thay đổi đi qua PR, thay đổi ngưỡng DUYỆT / ICD / topic cần ADR (`docs/adr/`). Bản sao máy đọc của M15 và ICD: `docs/icd/`.


Dec 5, 2026 · @TanDatEmb

## Nguyên tắc chốt

Chưa viết code cho tới khi đủ 4 thứ trong hồ sơ này được duyệt: kiến trúc LIO cụ thể kèm ICD, kiến trúc dự án và quy trình, danh sách lỗi thấy trước có cơ chế chặn, và bộ kịch bản test có công cụ đã được kiểm chứng.

| # | Nguyên tắc | Hệ quả thiết kế |
| --- | --- | --- |
| N1 | Đánh giá LIO theo **chất lượng dữ liệu đang nhận**, không theo độ cao | Trạng thái LIO lấy từ số điểm hợp lệ, trị riêng ma trận thông tin, tỷ lệ inlier, phần dư chuẩn hoá. Không có ngưỡng độ cao nào |
| N2 | Cái cần thấy là **vật thể xung quanh**, không phải mặt đất | Không có điều kiện "thấy đất". Trục nào không có cấu trúc khoá thì trục đó suy biến, đo bằng trị riêng |
| N3 | Tầm LiDAR không có ngưỡng cứng 40 m; điểm xa chỉ kém chính xác hơn | Dùng mọi điểm trong 0.1–100 m (cut-off của Mid-360S). Trọng số mỗi điểm theo σ(r): xa thì σ lớn, gần thì chính xác hơn |
| N4 | Lọc phản xạ từ thân máy (vòng bảo vệ) bằng mặt nạ hiệu chỉnh trên thiết bị | Công cụ hiệu chỉnh chạy được cả SITL lẫn máy thật; mặt nạ là file có phiên bản, gắn với khung máy và số serial LiDAR |
| N5 | RTK chỉ dùng cho bay đánh giá | Bay thường không cần RTK. Bay đánh giá ghi RTK làm ground truth, không đưa vào bộ lọc. Thứ tự bắt buộc: SITL gz → dataset → bay thật; chỉ bay thật khi SITL và dataset đã đạt |
| N6 | Một nền LIO đã kiểm chứng + phần thêm trực giao (không "lẩu") | Nền OctVox/HKNN + IEKF; mỗi phần thêm có lý do và số đo riêng |
| N7 | Công cụ test cũng phải được chứng minh đúng | Mỗi công cụ có test vàng với sai số biết trước và một biến thể "phải trượt" |

**Mô hình nhiễu điểm, điều kiện và ngưỡng:** chỉ định nghĩa ở mục Kiến trúc toán học (M1–M16). Các mục khác của hồ sơ chỉ dẫn chiếu, không chép lại số.

## Kiến trúc LIO core

T2 (10 Hz) xử lý LiDAR và xuất một gói thông tin 6×6 mỗi scan; T1 (nhịp IMU 200 Hz) là bộ lọc duy nhất, hợp nhất gói này với IMU và các nguồn từ FC, rồi xuất EV cho PX4.

*(Sơ đồ khối LIO 8 khối, 2 luồng: xem bản Claude Doc gốc; nội dung đầy đủ ở bảng "Các khối LIO" bên dưới.)*

Bản đồ chỉ được chèn sau khi T1 trả Ack, nên một scan bị T1 từ chối không bao giờ làm hỏng bản đồ. L6 chuyển chế độ theo chỉ số chất lượng Q1–Q6, không theo độ cao.

## Các khối LIO

Tám khối, hai luồng. T2 (10 Hz) biến mỗi scan thành một gói thông tin 6×6; T1 (nhịp IMU 200 Hz) là bộ lọc duy nhất, nhận gói đó cùng các nguồn khác. Bản đồ chỉ được chèn sau khi T1 xác nhận (Ack).

| Khối | Đầu vào | Xử lý | Đầu ra | Tham số chính (PROVISIONAL) |
| --- | --- | --- | --- | --- |
| L0 Driver và thời gian | Livox Mid-360S qua Ethernet | Package `livox_driver` trong repo (viết mới, tham khảo CP: SDK2 nhúng, gói spherical, chỉ nhận thời gian PTP, theo dõi đứt UDP); `ptp4l` trên Orin làm master; driver đổi gia tốc g → m/s² đúng một lần ở biên ROS; bỏ tia no-return (depth 0) khỏi LIO | ScanFrame, ImuSample |  |
| L1 Tiền xử lý | ScanFrame thô | Lọc điểm theo U\_j (M4); bỏ NaN / trùng; hạ mẫu voxel thích nghi; gán σ\_j (M5) | Điểm sạch kèm σ | M15 |
| L1a Mặt nạ thân | File `body_mask` (§công cụ hiệu chỉnh) | Lưới góc 2D trong khung LiDAR, ô lõi và ô viền (M5) | Số điểm bị bỏ mỗi scan (giám sát) | M5, M15 |
| L2 Khử méo | Điểm + IMU của cửa sổ scan | Lan truyền IMU trong scan, đưa mọi điểm về thời điểm t\_end; cùng chuỗi IMU nhân quả với T1 (M4) | Scan đã khử méo tại t\_end | M4 |
| L3 Đăng ký scan | Scan tại t\_end + tiên nghiệm từ T1 + bản đồ | Point-to-plane, kNN trong OctVox (HKNN); IEKF có cổng theo hiệp phương sai và trọng số Huber (M6) | Gói (Λ, η, T\_lin, scan\_id) + Q₁–Q₅, s (M6, M11) | M6, M15 |
| L4 Suy biến và chất lượng | H, phần dư | Chuẩn hoá, trị riêng, α theo hướng, chiếu gói (M7); thang chất lượng (M11) | Gói đã chiếu + `lio_quality` | M15 |
| L5 Bản đồ | Scan đã đăng ký + Ack từ T1 | OctVox + HKNN, bể bộ nhớ tĩnh, LRU theo không gian, không TTL; BOOTSTRAP và bộ đệm ứng viên theo M11; toạ độ double hoặc theo khối (M1) | Bản đồ cục bộ trong {O} | Vùng 240 × 240 m, biên z, K\_boot, N\_prom: M15 |
| L6 Mất và có lại LiDAR | Trạng thái chất lượng theo thời gian | Chế độ BOOTSTRAP / MAINTAIN / BLIND / PROBATION (M11); cổng giữ hay xoá bản đồ (M12); xoá bản đồ không đổi khung (M10). Không theo độ cao | `map_frame_changed`; EV liên tục (Δ hấp thụ vào F) | M15 |
| L7 Khởi tạo | IMU + scan đầu khi đứng yên | Đứng yên (M15): căn trọng lực, ước bias gyro; scan đầu làm gốc {O}; khởi tạo lại khi đang bay qua BOOTSTRAP (M11) | Trạng thái ban đầu, P0 | M15 |
| T1 Bộ lọc | IMU, gói LiDAR, GNSS, OF, baro, mag, range | ESIKF 21 trạng thái (M2–M3), phát lại OOSM (M13), Joseph; phân xử nguồn 5 Hz | EV sang PX4, LidarPosteriorAck sang T2 | Nhịp IMU 200 Hz, SCHED\_FIFO; watchdog timer riêng (M13) |

**Giải quyết mâu thuẫn cũ:** ARCH v1 K6 (mất > 0.5 s thì luôn xoá bản đồ) bị thay bằng SPEC §10 (giữ nếu qua cổng, không thì xoá), vì điều kiện bay liên tục khi mất/có bản đồ đã được chủ dự án xác nhận. Hai đường đều giữ EV liên tục.

**Lý do điểm xa được giữ:** khi ít vật thể gần (bay cao, bãi trống), vài bề mặt xa 60–100 m vẫn khoá được yaw và phương ngang với σ lớn hơn. Bỏ chúng là mất thông tin; giữ với trọng số đúng thì P phản ánh trung thực.

## Chất lượng dữ liệu LIO

Định nghĩa chỉ số, trạng thái GOOD / DEGRADED / BLIND, phán quyết từng gói và ngưỡng: xem M7, M8, M11, M15. **Công bố:** `lio_quality` 10 Hz cho planner và log: trạng thái, 6 giá trị ρ\_k, N\_in, tỉ lệ inlier, s = χ²/dof, số điểm bị mặt nạ thân bỏ. Planner dùng σ và trạng thái này để nới biên và giới hạn tốc độ, không dùng độ cao.

## Kiến trúc toán học

**Nguồn chân lý duy nhất.** Mọi định nghĩa, điều kiện và ngưỡng chỉ ghi ở M1–M16; các mục khác chỉ dẫn chiếu. Trạng thái từng ngưỡng (DUYỆT / TREO) ở M15. Bản này gộp góp ý review 2026-12-05 đã được chủ dự án duyệt.

### M1. Ký hiệu và khung

- Khung: {L} LiDAR, {I} IMU của Mid-360S, {B} thân FC (FRD), {S} khung cảm biến phụ (OF, ToF, anten GNSS), {O} bản đồ LIO (trục z ngược trọng lực), {E} ENU cục bộ tại gốc toàn cục, F khung công bố cho PX4.
- T\_a^b = (R\_a^b, p\_a^b) ∈ SE(3) đưa toạ độ từ {a} sang {b}. Ngoại tham T\_L^I, T\_B^I, T\_S^I cố định, đọc từ `extrinsics.yaml`.
- Phép mũ trên SO(3) và khung 4 bậc tự do:

```latex
\mathrm{Exp}(\phi)=I+\frac{\sin\|\phi\|}{\|\phi\|}[\phi]_\times+\frac{1-\cos\|\phi\|}{\|\phi\|^2}[\phi]_\times^2,\qquad R_z(\psi)=\mathrm{Exp}(\psi e_z),\qquad \mathcal T(\psi,t)=(R_z(\psi),t)
```

- f̂ = 𝒯(ψ\_f, p\_f) là ước lượng T\_O^E (nằm trong trạng thái). F = 𝒯(ψ\_F, p\_F) là khung công bố, hằng số giữa hai sự kiện đổi khung (M10).
- Toạ độ bản đồ L5 lưu bằng `double`, hoặc toạ độ cục bộ theo khối (gốc khối `double` + độ lệch `float`), để giữ phân giải mm khi bay xa gốc. Góc so sánh qua wrapToPi(·) ∈ (−π, π\].

### M2. Trạng thái, sai số và trọng lực

```latex
x=\big(R,\;p,\;v,\;b_g,\;b_a,\;\psi_f,\;p_f,\;b_h,\;z_t\big),\qquad R=R_I^O\in SO(3),\;\; p=p_I^O,\;\; v=v_I^O\in\mathbb R^3
```

b\_g, b\_a: bias gyro và gia tốc; (ψ\_f, p\_f): f̂; b\_h: bias baro; z\_t: độ cao mặt đất trong {O}.

```latex
\delta x=(\delta\theta,\delta p,\delta v,\delta b_g,\delta b_a,\delta\psi_f,\delta p_f,\delta b_h,\delta z_t)\in\mathbb R^{21},\qquad R=\hat R\,\mathrm{Exp}(\delta\theta),\quad y=\hat y+\delta y\ \text{với mọi thành phần còn lại}
```

Ký hiệu x = x̂ ⊞ δx. Sau mỗi cập nhật: x̂ ← x̂ ⊞ δx, rồi P ← G P Gᵀ với G = blockdiag(J\_r(δθ), I₁₈), J\_r là Jacobian phải của SO(3):

```latex
J_r(\phi)=I-\frac{1-\cos\|\phi\|}{\|\phi\|^2}[\phi]_\times+\frac{\|\phi\|-\sin\|\phi\|}{\|\phi\|^3}[\phi]_\times^2
```

**Hiệp phương sai khởi tạo L7 (ADR-0005).** Góc roll/pitch lấy từ gia tốc đo khi đứng yên nên tương quan với bias gia tốc chưa biết. Với n̂ = R̂₀ᵀe\_z, bỏ hai số hạng chéo dưới đây là sai:

```latex
P_{0,\theta\theta}=\sigma_{anchor,\psi}^2\,\hat n\hat n^\top+\frac{1}{\gamma^2}[\hat n]_\times\big(P_{0,b_a}+\Sigma_{\bar n_a}\big)[\hat n]_\times^\top,\qquad P_{0,\theta b_a}=\frac{1}{\gamma}[\hat n]_\times P_{0,b_a},\qquad P_{0,b_a\theta}=P_{0,\theta b_a}^\top
```

Σ\_n̄a là hiệp phương sai của trung bình nhiễu gia tốc trong cửa sổ đứng yên.

Trọng lực theo công thức chuẩn WGS84 tại vĩ độ φ₀ và độ cao h₀ của gốc (không có GNSS thì lấy theo cấu hình vùng bay):

```latex
g^O=(0,0,-\gamma),\qquad \gamma(\varphi_0,h_0)=9.780327\big(1+0.0053024\sin^2\varphi_0-0.0000058\sin^2 2\varphi_0\big)-3.086\cdot10^{-6}h_0\ \ \mathrm{m/s^2}
```

Ví dụ: TP.HCM (φ ≈ 10.8°) γ ≈ 9.782; Hà Nội (φ ≈ 21°) γ ≈ 9.787 m/s². Hằng 9.80665 lệch \~0.02 m/s², không dùng.

### M3. Lan truyền IMU

T1 chạy theo sự kiện, mỗi mẫu IMU một bước (200 Hz với cả hai nguồn). Đầu vào (ω\_m, a\_m, dt): nguồn Mid-360S lấy từ `sensor_msgs/Imu` (driver đã đổi g → m/s² đúng một lần); nguồn FC đổi ω\_m = Δθ/dt, a\_m = Δv/dt. Đặt ω̄ = ω\_m − b̂\_g, ā = a\_m − b̂\_a.

```latex
\dot R=R[\bar\omega-n_g]_\times,\quad \dot p=v,\quad \dot v=R(\bar a-n_a)+g^O,\quad \dot b_g=n_{bg},\quad \dot b_a=n_{ba},\quad \dot\psi_f=n_\psi,\quad \dot p_f=n_{pf},\quad \dot b_h=n_{bh},\quad \dot z_t=n_{zt}
```

```latex
\hat R_{k+1}=\hat R_k\,\mathrm{Exp}(\bar\omega\Delta t),\qquad \hat v_{k+1}=\hat v_k+(\hat R_k\bar a+g^O)\Delta t,\qquad \hat p_{k+1}=\hat p_k+\hat v_k\Delta t+\tfrac12(\hat R_k\bar a+g^O)\Delta t^2
```

Động học sai số liên tục (các khối khác bằng 0):

```latex
\dot{\delta\theta}=-[\bar\omega]_\times\delta\theta-\delta b_g-n_g,\qquad \dot{\delta v}=-\hat R[\bar a]_\times\delta\theta-\hat R\,\delta b_a-\hat R\,n_a,\qquad \dot{\delta p}=\delta v
```

```latex
Q_c=\mathrm{diag}\big(\sigma_g^2I_3,\ \sigma_a^2I_3,\ \sigma_{bg}^2I_3,\ \sigma_{ba}^2I_3,\ q_\psi,\ q_{pf}I_3,\ q_{bh},\ q_{zt}\big)
```

**Lan truyền hiệp phương sai rời rạc (ADR-0005).** Φ\_d là Jacobian của đúng phép truy hồi danh định ở trên (Φ = I + 𝐅Δt lệch quá 1e−6). Φ\_d = I trừ các khối:

```latex
\Phi_{\theta\theta}=\mathrm{Exp}(-\bar\omega\Delta t),\ \ \Phi_{\theta b_g}=-J_r(\bar\omega\Delta t)\Delta t,\ \ \Phi_{p\theta}=-\tfrac12\hat R[\bar a]_\times\Delta t^2,\ \ \Phi_{pv}=I\Delta t,\ \ \Phi_{pb_a}=-\tfrac12\hat R\Delta t^2,\ \ \Phi_{v\theta}=-\hat R[\bar a]_\times\Delta t,\ \ \Phi_{vb_a}=-\hat R\Delta t
```

Nhiễu quá trình rời rạc hoá theo mật độ phổ liên tục, không coi mỗi bước là một mẫu nhiễu độc lập (cách đó làm P đổi 25 % chỉ vì tách một khoảng làm đôi). Với 𝐅 và 𝐆 liên tục ở trên, N = 𝐆 Q\_c 𝐆ᵀ:

```latex
Q_d=N\Delta t+\big(\mathbf F N+N\mathbf F^\top\big)\frac{\Delta t^2}{2}+\mathbf F N\mathbf F^\top\frac{\Delta t^3}{3},\qquad P^-=\Phi_dP\Phi_d^\top+Q_d
```

Chuỗi gia tốc → vận tốc → vị trí được tích đúng nên không đổi khi tách khoảng; các số hạng bị bỏ (từ 𝐅² trở lên) rất nhỏ ở dt ≤ 5 ms.

Mẫu k+1 (ω\_m, a\_m) áp cho khoảng (t\_k, t\_{k+1}]. Mốc t\_m nằm giữa hai mẫu (phép đo trễ, tư thế tại t\_e) được tách thành hai bước cùng dùng mẫu k+1, khi chạy đúng thứ tự cũng như khi phát lại.

**Đứt IMU (ADR-0005).** dt ≤ 0: loại mẫu, không đổi mốc. dt > 20 ms: không loại; chia khoảng đứt thành các bước ≤ 5 ms giữ mẫu mới, σ\_g² và σ\_a² nhân `imu_gap_noise_scale`, health DEGRADED, mốc thời gian dời tới mẫu mới. dt > 100 ms: EV đã ngừng (M13) và chỉ phát lại sau khi một gói LiDAR hoặc một phép đo vị trí GNSS được nhận.

σ\_g, σ\_a, σ\_bg, σ\_ba từ Allan variance đo trên chính IMU; q\_ψ, q\_pf, q\_bh, q\_zt chỉnh theo NEES (nếu NEES quá tự tin theo yaw: thử FEJ hoặc chỉnh Q trước, D-d).

**Bão hoà (O6):** mẫu không dùng để cập nhật bias khi tồn tại trục i với |ω\_m,i| ≥ k\_sat·FS\_g hoặc |a\_m,i| ≥ k\_sat·FS\_a. Cụ thể (ADR-0005): từ mẫu bão hoà, các hàng K của b\_g (hoặc b\_a) đặt 0 và P cập nhật dạng Joseph cho đến hết gói LiDAR đầu tiên được nhận có t\_end không sớm hơn mẫu bão hoà cuối (scan chứa đoạn bão hoà hoặc scan sau nó). GNSS không tắt mặt nạ trước gói đó; chỉ khi L6 đang BLIND thì phép đo vị trí GNSS đầu tiên được nhận có t\_m không sớm hơn mẫu bão hoà cuối mới tắt được mặt nạ. σ\_g² (hoặc σ\_a²) của mẫu bão hoà nhân `o6_noise_scale`.

### M4. Điểm hợp lệ và khử méo

Điểm j từ driver: (r\_j, a\_j, e\_j, t\_j), a là phương vị FLU, e = 90° − θ\_Livox:

```latex
p_j^L=r_j\,[\cos e_j\cos a_j,\ \cos e_j\sin a_j,\ \sin e_j]^\top,\qquad u_j=p_j^L/r_j
```

Điểm được dùng khi và chỉ khi (không có điều kiện nào theo độ cao):

```latex
U_j\;\Leftrightarrow\; r_{\min}\le r_j\le r_{\max}\ \wedge\ \neg\,\mathrm{masked}(p_j^L)\ \wedge\ \mathrm{ptp}_j=1\ \wedge\ \mathrm{tag}_j\in\mathcal G
```

r\_j = 0 (no-return) vi phạm r\_min nên bị loại. masked(·) ở M5; 𝒢 là tập tag được nhận (kiểm bằng kịch bản mưa/bụi/kính).

Khử méo về t\_e dùng **cùng chuỗi IMU nhân quả với T1** (không lọc zero-phase: lọc sau lấy mẫu không chữa được gập phổ và còn xoá rung thật của đầu LiDAR). T\_I^O(t) nội suy tuyến tính p và Exp/Log cho R:

```latex
q_j=\big(T_I^O(t_e)\big)^{-1}\,T_I^O(t_j)\,T_L^I\,p_j^L,\qquad \|e_j\|\le\big(\|\delta v\|+r_j\|\delta\omega\|\big)(t_e-t_j)
```

**Tư thế tại t\_e (ADR-0005).** T1 chờ mẫu IMU đầu tiên có t ≥ t\_e rồi nội suy (tách khoảng như M3), không ngoại suy. Quá 3 dt\_IMU (15 ms) sau t\_e chưa có mẫu đó thì bỏ scan và tính vào tỉ lệ NACK (M13).

### M5. Nhiễu điểm và mặt nạ thân

Phương sai điểm theo pháp tuyến n\_j (khung {O}) của mặt phẳng khớp; hướng tia đưa về {O} bằng **cùng tư thế nội suy tại t\_j** như khi khử méo (M4), không dùng tư thế cuối scan R̂ (quay 0.5 rad trong scan thì c\_j sai từ cos 0.5 thành 1, điểm ở 100 m bị đánh trọng số quá ~40 lần; kiểm số: `ci/scripts/tests/test_spec_numeric_gnss_ev.py`):

```latex
c_j=n_j^\top R_I^O(t_j)\,R_L^I\,u_j,\qquad \sigma_j^2=\sigma_{range}^2c_j^2+r_j^2\big(\sigma_{ang}^2+\theta_{vib}^2\big)\big(1-c_j^2\big)+\sigma_{plane}^2
```

σ\_plane là độ dày mặt phẳng bản đồ (từ λ₁ của PCA, M6); θ\_vib đo từ phổ rung.

**Mặt nạ thân — lưới góc 2D (φ, θ)** trong {L}. Hiệu chuẩn trên N\_w cửa sổ, mỗi cửa sổ dài W\_c (≥ thời gian phủ FOV của kiểu quét không lặp). Với ô a: h(a) là tỉ lệ cửa sổ có ít nhất một điểm ở r ≤ r\_lim; r\_b(a) là tầm lớn nhất của các điểm đó.

```latex
\mathcal C=\{a:\ h(a)\ge h_{\min}\},\qquad \mathcal B=\mathcal N_1(\mathcal C)\setminus\mathcal C,\qquad \mathrm{masked}(p)\Leftrightarrow a(p)\in\mathcal C\ \vee\ \big(a(p)\in\mathcal B\wedge r\le \bar r_b(a)+\Delta r_{veil}\big)
```

Ô lõi 𝒞 che toàn dải tầm (chặn cả điểm lẫn phía sau thanh chắn); ô viền ℬ chỉ che tới r̄\_b + Δr\_veil, với r̄\_b là r\_b lớn nhất của các ô lõi kề. Lần hiệu chuẩn hợp lệ khi:

```latex
H_{stand}>r_{lim}\ \ (\text{mặt đất luôn ngoài } r_{lim}\ \text{với mọi hướng}),\qquad \max|\text{roll}|\ge\theta_{exc}\wedge\max|\text{pitch}|\ge\theta_{exc}\wedge \text{yaw quét đủ }360^\circ\ \ (\text{kiểm bằng IMU})
```

Cấm cầm tay. Không đạt ⇒ công cụ từ chối, báo lý do.

### M6. Đo LiDAR: điểm – mặt phẳng và vòng lặp IEKF ở T2

T1 gửi T2 prior (T̄, P₆) tại t\_e kèm `scan_id` và lưu bản sao theo `scan_id` (dùng lại ở M8). Prior đưa vào tiếp tuyến hiện tại qua J\_r⁻¹ của phần quay (thiếu nó thì với P₆ không đẳng hướng vòng lặp hội tụ sai điểm; P₆ đẳng hướng che lỗi này vì J\_r⁻¹(e)e = e). Kiểm số (Jacobian H\_j bằng sai phân hữu hạn; vòng lặp hội tụ về điểm dừng của chi phí prior + đo với prior lệch, đẳng hướng, không đẳng hướng và có tương quan, prior chỉ tính một lần): `ci/scripts/tests/test_spec_numeric_m6.py`. Với k điểm bản đồ gần nhất của R q\_j + p: tâm m̄, trị riêng λ₁ ≤ λ₂ ≤ λ₃, vector riêng e₁:

```latex
n_j=e_1,\ \ d_j=-n_j^\top\bar m,\qquad \Pi_j\Leftrightarrow k\ge5\ \wedge\ \frac{\lambda_1}{\lambda_2}\le\kappa\ \wedge\ \max_i|n_j^\top m_i+d_j|\le\epsilon_\Pi
```

```latex
r_j(x)=n_j^\top(Rq_j+p)+d_j,\qquad H_j=\big[-n_j^\top\hat R[q_j]_\times\ \ \ n_j^\top\big]\in\mathbb R^{1\times6}
```

Cổng inlier theo hiệp phương sai dự đoán; P^{(i)} không co ở vòng 0–1 để giữ vùng hội tụ khi prior lệch (re-entry):

```latex
j\in\mathcal I^{(i)}\Leftrightarrow \Pi_j\wedge|r_j^{(i)}|\le3s_j^{(i)},\quad s_j^{(i)2}=H_jP^{(i)}H_j^\top+\sigma_j^2,\quad P^{(0)}=P^{(1)}=P_6,\ \ P^{(i)}=\big(J_e^{(i)\top}P_6^{-1}J_e^{(i)}+\Lambda^{(i-1)}\big)^{-1}\ (i\ge2)
```

Trọng số Huber (k\_H = 1.345: hiệu suất 95 % khi nhiễu Gauss) và gói thông tin tại T\_lin, **có** trọng số Huber, **không** chứa prior:

```latex
w_j=\min\Big(1,\ \frac{k_H\,\sigma_j}{|r_j|}\Big),\qquad \Lambda=\sum_{j\in\mathcal I}\frac{w_jH_j^\top H_j}{\sigma_j^2},\qquad \eta=\sum_{j\in\mathcal I}\frac{w_jH_j^\top r_j}{\sigma_j^2}
```

```latex
e^{(i)}=\hat\xi^{(i)}\boxminus\bar T,\quad J_e^{(i)}=\mathrm{blockdiag}\big(J_r^{-1}(e_\theta^{(i)}),\,I_3\big),\qquad \Delta^{(i)}=-\big(J_e^{(i)\top}P_6^{-1}J_e^{(i)}+\Lambda^{(i)}\big)^{-1}\Big(\eta^{(i)}+J_e^{(i)\top}P_6^{-1}e^{(i)}\Big),\qquad \hat\xi^{(i+1)}=\hat\xi^{(i)}\boxplus\Delta^{(i)}
```

```latex
i^*=\min\Big\{i:\ \big\|(\ell\,\Delta^{(i)}_\theta,\ \Delta^{(i)}_p)\big\|<0.01\,\mathrm{m}\Big\},\qquad Q_5\Leftrightarrow i^*\le N_{it},\qquad T_{lin}=\hat\xi^{(i^*)}
```

ℓ là trung vị r\_j của inlier. Đây là tiêu chí dừng duy nhất (L3, Q5 cũ đã bỏ).

**Hiệu chỉnh theo χ²/dof (T2, ngay sau vòng lặp, trước M7).** c\_H là hệ số nhất quán Huber: với nhiễu Gauss, E\[w z²\] = P(|Z| ≤ k\_H):

```latex
s=\frac{1}{c_H\,(N_{in}-6)}\sum_{j\in\mathcal I}\frac{w_jr_j^2}{\sigma_j^2},\quad c_H=P(|Z|\le k_H)=0.8214;\qquad (\Lambda,\eta)\leftarrow\frac{(\Lambda,\eta)}{\max(1,s)},\qquad \text{bỏ gói}\Leftrightarrow s>s_{\max}
```

ρ\_k, α\_k (M7) tính trên Λ đã chia; M8 không chia lại. s < 0.5 không bỏ gói, không trượt Q₄, chỉ bật cờ chẩn đoán `SIGMA_OVERESTIMATED`.

### M7. Suy biến

```latex
D=\mathrm{diag}(\ell^{-1}I_3,\ I_3),\qquad \Lambda_n=D^\top\Lambda D=\sum_{k=1}^{6}\lambda_k u_ku_k^\top,\qquad \rho_k=\frac{\lambda_k}{\lambda_{ref}},\quad \lambda_{ref}=\Big(\frac{3}{\sigma_{loc}}\Big)^2=3600\,\mathrm{m^{-2}}\ \ (\sigma_{loc}=0.05\,\mathrm m)
```

ρ\_k ≥ 1 nghĩa là riêng một quét đã cho σ ≤ σ\_loc/3 theo hướng k. Trọng số theo hướng và gói sau chiếu (α ≡ 1 trả lại đúng Λ, η; mọi α giữ Λ̃ đối xứng nửa xác định dương và Λ̃x\* = η̃ với nghiệm x\* của gói gốc, tức chỉ bớt thông tin, không dời ước lượng; kiểm số với ℓ ≠ 1 và Λ suy biến: `ci/scripts/tests/test_spec_numeric_m7.py`):

```latex
\alpha_k=\mathrm{clip}\Big(\frac{\rho_k-\rho_{lo}}{1-\rho_{lo}},0,1\Big),\qquad \tilde\Lambda=D^{-\top}\Big(\sum_k\alpha_k\lambda_ku_ku_k^\top\Big)D^{-1},\qquad \tilde\eta=D^{-\top}\Big(\sum_k\alpha_ku_ku_k^\top\Big)D^\top\eta
```

Không dùng chỉ số N\_eff (Kish hay Σ(σ\_ref/σ)²): cả hai đo sai lượng thông tin. Lượng thông tin do ρ\_k đo; số điểm chỉ dùng N\_in = |ℐ| làm điều kiện tối thiểu (M11).

### M8. T1 hợp nhất gói LiDAR

Cổng gói cũ đo phần T1 trôi trong lúc T2 xử lý (không gồm phần sửa hợp lệ của chính scan); T̄ lấy theo `scan_id`:

```latex
(\Delta\theta_s,\Delta p_s)=\hat x^-_\xi(t_e)\boxminus\bar T_{scan\_id},\qquad \mathrm{STALE}\Leftrightarrow\big\|(\ell\,\Delta\theta_s,\ \Delta p_s)\big\|>d_{assoc},\quad d_{assoc}=\tfrac12 s_{vox}
```

ℓ là trung vị tầm inlier do T2 tính (M6) và gửi trong `LidarInfoPacket` (`median_range_m`); T1 không tự ước lượng lại (ADR-0005).

Re-entry đi qua cùng cổng (T̄ chính là prior đã gửi nên Δ\_s ≈ 0); không có đường hợp nhất riêng.

Viết gói thành phép đo ảo hạng r (xử lý được Λ̃ suy biến), với Λ̃ = U\_r diag(μ) U\_rᵀ, μ\_i > 0, S = \[I₆ 0\], δ\_lin = x̂⁻\_ξ ⊟ T\_lin. Gói nằm trong tiếp tuyến tại T\_lin còn T1 cập nhật R = R̂ Exp(δθ), nên (x̂⁻ ⊞ δx) ⊟ T\_lin ≈ δ\_lin + J\_lin S δx, cùng phép chuyển J\_r⁻¹ như prior ở M6 (lệch yaw 0.05 rad đã cho số hạng chéo ≈ 0.025). Cập nhật này trùng với cập nhật dạng thông tin của chi phí ½(J\_linSδx + δ\_lin)ᵀΛ̃(J\_linSδx + δ\_lin) + η̃ᵀ(J\_linSδx + δ\_lin), vì η̃ nằm trong ảnh của Λ̃ (M7) (kiểm số với P có tương quan chéo, hạng 1–6: `ci/scripts/tests/test_spec_numeric_m8.py`; phép chuyển tiếp tuyến bằng sai phân hữu hạn: `test_spec_numeric_m8_tangent.py`):

```latex
J_{lin}=\mathrm{blockdiag}\big(J_r^{-1}(\delta_{lin,\theta}),\,I_3\big),\qquad \tilde H=\mathrm{diag}(\sqrt{\mu})\,U_r^\top J_{lin}S\in\mathbb R^{r\times21},\qquad \tilde y=-\mathrm{diag}(\sqrt{\mu})^{-1}U_r^\top\big(\tilde\eta+\tilde\Lambda\,\delta_{lin}\big),\qquad \tilde R=I_r
```

```latex
S_\nu=\tilde HP^-\tilde H^\top+I_r,\quad \mathrm{NIS}=\tilde y^\top S_\nu^{-1}\tilde y,\quad Q_6\Leftrightarrow\mathrm{NIS}\le\chi^2_{r,0.99};\qquad K=P^-\tilde H^\top S_\nu^{-1},\ \ \delta x=K\tilde y,\ \ P^+=(I-K\tilde H)P^-(I-K\tilde H)^\top+KK^\top
```

Nhận ⇔ ¬STALE ∧ Q₆ ⇒ ACK(T\_post), T2 chèn bản đồ theo T\_post; ngược lại NACK(STALE | CHI2). Gói đã ACK khi bị phát lại (M13) được áp lại như đã lưu, không chạy lại cổng, không gửi lại ACK, không chèn lại bản đồ.

### M9. Các nguồn khác trong T1

Cổng và cập nhật chung (m = số chiều; thành phần góc của ν lấy wrapToPi):

```latex
\nu=z-h(\hat x),\quad S=HP^-H^\top+R,\quad \text{nhận}\Leftrightarrow\nu^\top S^{-1}\nu\le\chi^2_{m,0.99},\quad K=P^-H^\top S^{-1},\quad P^+=(I-KH)P^-(I-KH)^\top+KRK^\top
```

Jacobian có dạng đóng ghi dưới đây; phần theo δθ của từ kế, OF và ToF tính bằng tự đạo hàm, unit test so với sai phân hữu hạn (sai ≤ 1e−6).

**GNSS** (ℓ\_g: cánh tay đòn anten trong {I}; z đổi LLA → ENU tại gốc):

```latex
h_{gp}=R_z(\psi_f)(p+R\ell_g)+p_f;\quad \frac{\partial h}{\partial\delta\theta}=-R_z\hat R[\ell_g]_\times,\ \frac{\partial h}{\partial\delta p}=R_z,\ \frac{\partial h}{\partial\delta\psi_f}=e_z\times R_z(p+R\ell_g),\ \frac{\partial h}{\partial\delta p_f}=I;\quad R=\mathrm{diag}(\bar e_h^2,\bar e_h^2,\bar e_v^2)
```

```latex
h_{gv}=R_z(\psi_f)\big(v+R[\bar\omega]_\times\ell_g\big);\quad \frac{\partial h}{\partial\delta v}=R_z,\ \frac{\partial h}{\partial\delta\psi_f}=e_z\times h_{gv},\ \frac{\partial h}{\partial\delta\theta}=-R_z\hat R\big[[\bar\omega]_\times\ell_g\big]_\times,\ \frac{\partial h}{\partial\delta b_g}=R_z\hat R[\ell_g]_\times
```

ē\_h = max(eph, σ\_floor,h), ē\_v = max(epv, σ\_floor,v); R\_gv = s\_variance·I₃ có sàn. Ba lớp kiểm chạy trước χ² (t\_r: thời điểm bắt lại):

```latex
G_1:\ \big\|\big(z_{gp}(t)-z_{gp}(t-W_1)\big)-\big(\hat h_{gp}(t)-\hat h_{gp}(t-W_1)\big)\big\|\le3\sigma_d,\quad \sigma_d^2=\sigma_{rel,G}(W_1)^2+\sigma_{ref}^2,\ W_1=1\,\mathrm{s}
```

```latex
G_2:\ \|\Pi_h\Delta_2\|\le3\max\big(\sigma_{P3}(W_2),\sqrt2\,\bar e_h\big)\ \wedge\ |e_z^\top\Delta_2|\le3\max\big(\sigma_{P3}(W_2),\sqrt2\,\bar e_v\big),\quad \Delta_2=z_{gp}(t)-z_{gp}(t-W_2)-\int_{t-W_2}^{t}z_{gv}\,d\tau,\qquad W_2=\begin{cases}W_{2,full}&\text{LIO GOOD}\\ \min(W_{2,full},\ t-t_r)&\text{LIO không GOOD}\end{cases}
```

```latex
G_3:\ \mathrm{jam}<3\wedge\mathrm{spoof}<3;\qquad \dot m_{\min}=\frac{3\sigma_{P3}}{W_2}\ \ (\text{dốc nhỏ nhất G}_2\text{ bắt được})
```

- G₂ kiểm riêng phần ngang và phần đứng, mỗi phần theo sàn của nó: một sàn ngang cho phần dư 3D thì nhiễu độ cao bình thường (ē\_v ≫ ē\_h) làm rơi cả epoch, mất luôn vị trí ngang và Doppler (kiểm số: `test_spec_numeric_gnss_ev.py`).
- LIO GOOD: sau khi bắt lại chờ đủ W\_2,full lịch sử mới hợp nhất (LIO đang dẫn nên không vội). LIO không GOOD: dùng cửa sổ co giãn, sàn √2·ē\_h. G₁ cần t − t\_r ≥ W₁.
- Bỏ epoch khi ¬G₁ ∨ ¬G₂; ¬G₃ ⇒ GNSS\_POS, GNSS\_DOP ISOLATED. Bắt lại khi G₁ ∧ G₂ đúng N\_reacq epoch liên tiếp.
- Lệch cố định (bậc rồi giữ) lọt G₁, G₂ nhưng bị χ² bắt so với trạng thái khi LIO GOOD; khi không có LIO là giới hạn đã khai báo (DR S-WRONGFIX).

**Baro:**

```latex
h_b=p_z+p_{f,z}+b_h
```

**Từ kế** (R^E = R\_z(ψ\_f) R R\_B^I; đã trừ độ lệch từ tại gốc):

```latex
h_m=\mathrm{atan2}\big(R^E_{21},R^E_{11}\big),\quad \nu_m=\mathrm{wrapToPi}(z_m-h_m),\quad \frac{\partial h_m}{\partial\delta\psi_f}=1,\quad \sigma_m
```

```latex
M_{ok}\Leftrightarrow\big|\|B\|-B_{WMM}\big|\le3\sigma_B\ \wedge\ |\mathrm{dip}-\mathrm{dip}_{WMM}|\le3\sigma_{dip}\quad(\text{kiểm trước cất cánh; sai ⇒ từ kế ISOLATED từ đầu})
```

Trước khi khoá ENU, từ kế không được tự kéo σ\_ψ xuống dưới ngưỡng khoá, kể cả bằng chính cập nhật đang xét: với S\_m = H\_m P H\_mᵀ, bỏ cập nhật nếu S\_m ≤ σ²\_lock, nếu không thì nới phương sai đo để hậu nghiệm không xuống dưới σ²\_lock (chỉ kiểm tiên nghiệm thì một cập nhật vẫn vượt, ví dụ 2σ²\_lock và σ²\_m = σ²\_lock cho ⅔σ²\_lock):

```latex
R_m^{eff}=\max\Big(\sigma_m^2,\ \frac{S_m\,\sigma_{lock}^2}{S_m-\sigma_{lock}^2}\Big)\ \Rightarrow\ \frac{S_mR_m^{eff}}{S_m+R_m^{eff}}\ge\sigma_{lock}^2
```

Phát hiện nhiễu từ bằng trung bình **tròn** của innovation (trung bình số học sau wrapToPi cho +179°, −179° ra 0° thay vì 180°), hiệu chỉnh tương quan (τ\_c: thời gian tương quan của innovation, đo từ log; kiểm số: `ci/scripts/tests/test_spec_numeric.py`):

```latex
\bar\nu_m=\mathrm{atan2}\Big(\sum_{k\in W_m}\sin\nu_{m,k},\ \sum_{k\in W_m}\cos\nu_{m,k}\Big),\quad N_{ind}=\frac{W_m}{\tau_c},\qquad \mathrm{ISOLATED}\Leftrightarrow\|v_h\|\ge T20\ \wedge\ |\bar\nu_m|>3\sqrt{\bar S_m/N_{ind}}
```

Phục hồi (không tự phục hồi khi đứng yên hoặc hover):

```latex
\mathrm{RECOVER}\Leftrightarrow\|v_h\|\ge T20\ \wedge\ |\bar\nu_m|\le3\sqrt{\bar S_m/N_{ind}}\ \wedge\ M_{ok}\quad\text{liên tục }2W_m
```

**OF và ToF** (R\_S = R R\_S^I; ℓ\_S là tịnh tiến của T\_S^I, nên độ cao gốc tia là p\_z + (Rℓ\_S)\_z; b\_S: trục tia trong khung cảm biến; c là cos góc giữa tia và phương thẳng đứng; z\_of đã bù gyro tại adapter; kiểm số: `ci/scripts/tests/test_spec_numeric.py`):

```latex
z_{of}=\frac{\mathrm{pixel\_flow}-\mathrm{delta\_angle}}{dt},\quad c=-e_z^\top R_Sb_S,\quad d=\frac{p_z+e_z^\top R\ell_S-z_t}{c},\quad h_{rng}=d,\quad h_{of}=\frac1d\,\Pi_{of}R_S^\top\big(v+R[\bar\omega]_\times\ell_{of}\big)
```

```latex
\frac{\partial h_{rng}}{\partial(\delta p_z,\delta z_t)}=\Big(\frac1c,-\frac1c\Big),\qquad V_{rng}\Leftrightarrow d_{\min}\le z_{rng}\le d_{\max}\wedge c\ge c_{\min};\qquad V_{of}\Leftrightarrow V_{rng}\wedge q_{of}\ge q_{\min}\wedge\|z_{of}\|\le f_{\max}
```

**Bậc địa hình.** Sau N\_t mẫu ToF liên tiếp bị χ² loại, tính độ cao địa hình suy ra z̃\_k = p̂\_z + (R̂ℓ\_S)\_z − c\_k z\_rng,k; chỉ reset khi các mẫu nhất quán với nhau (tránh nhiễu mặt nước):

```latex
\mathrm{std}\{\tilde z_k\}\le3\sigma_{rng}\ \wedge\ \big|\overline{\tilde z}-\hat z_t\big|>3\sqrt{P_{zt}+\sigma_{rng}^2}\ \Rightarrow\ \hat z_t\leftarrow\overline{\tilde z},\quad P_{zt,\cdot}=P_{\cdot,zt}^\top\leftarrow J_tP,\quad P_{zt,zt}\leftarrow J_tPJ_t^\top+\bar c^2\sigma_{rng}^2,\quad J_t=\big[-e_z^\top\hat R\big([\ell_S]_\times+\bar z_{rng}[R_S^Ib_S]_\times\big)\ (\delta\theta),\ \ e_z^\top\ (\delta p),\ \ 0\ (\delta z_t)\big]
```

z̃ suy từ p̂\_z nên mang theo bất định của trạng thái: P mới lan truyền qua J\_t và giữ tương quan chéo. Gán σ²\_rng và xoá tương quan sẽ coi z̃ là mốc tuyệt đối độc lập, và lần cập nhật ToF kế tiếp tự tạo ra độ tin độ cao không có thật (P\_pz,pz = 1 m² tụt còn 0.0008 m²; kiểm số: `ci/scripts/tests/test_spec_m9_terrain_m11_bootstrap.py`). Không nhất quán ⇒ không reset, ToF tiếp tục bị loại; p\_z không bị kéo.

### M10. Khung f̂, F và EV

Tư thế EV (đổi ENU/FLU → NED/FRD bằng ma trận cố định M = \[\[0,1,0\],\[1,0,0\],\[0,0,−1\]\]) và hiệp phương sai gửi kèm, có sàn dương bằng kẹp trị riêng. Vị trí phát là gốc thân p + Rℓ\_B (ℓ\_B là tịnh tiến của T\_B^I), nên Σ\_p lan truyền khối 6×6 P\_θp của (δθ, δp) qua J\_B, gồm cả phần do sai tư thế nhân cánh tay đòn (kiểm số và sai phân hữu hạn: `ci/scripts/tests/test_spec_numeric.py`). Vận tốc phát là vận tốc gốc thân, cùng dạng với h\_gv của M9, nên Σ\_v lan truyền các khối (δθ, δv, δb\_g) và tương quan chéo của chúng qua J\_Bv (sai phân hữu hạn: `test_spec_numeric_gnss_ev.py`). σ²\_ψ lan truyền qua Jacobian của heading atan2(M₂₁, M₁₁) của tư thế thân phát ra; (R̂P\_θθR̂ᵀ)\_zz chỉ là sai quay quanh trục đứng, khi nghiêng 60° nó nhỏ hơn 4 lần (sai phân hữu hạn: `test_spec_numeric_gnss_ev.py`):

```latex
T_B^F=F\,T_I^O\,T_B^I,\quad J_B=\big[-\hat R[\ell_B]_\times\ \ I_3\big],\quad \Sigma_p=\mathrm{floor}\big(R_z(\psi_F)J_BP_{\theta p}J_B^\top R_z(\psi_F)^\top,\sigma_{EV,\min}^2\big),\quad v_{EV}=R_z(\psi_F)\big(\hat v+\hat R[\bar\omega]_\times\ell_B\big),\quad J_{Bv}=\big[-\hat R\big[[\bar\omega]_\times\ell_B\big]_\times\ (\delta\theta),\ \ I_3\ (\delta v),\ \ \hat R[\ell_B]_\times\ (\delta b_g)\big],\quad \Sigma_v=\mathrm{floor}\big(R_z(\psi_F)J_{Bv}P_{\theta vb_g}J_{Bv}^\top R_z(\psi_F)^\top,\sigma_{EV,v\min}^2\big),\quad \sigma_\psi^2=\max\big(J_\psi P_{\theta\theta}J_\psi^\top,\ \sigma_{EV,\psi\min}^2\big),\quad J_\psi=-\frac{\big(M_{11}e_2^\top-M_{21}e_1^\top\big)\hat R[R_B^Ie_1]_\times}{M_{11}^2+M_{21}^2},\ M=\hat RR_B^I
```

PX4 coi F là khung cục bộ tại gốc, nên lý tưởng F = f̂. Lệch chưa trả và sai toàn cục PX4 thấy tại xe:

```latex
\varepsilon=(\delta\psi,\delta p)=(\hat\psi_f-\psi_F,\ \hat p_f-p_F),\qquad \|e_{glob}\|\le|\delta\psi|\,\|p_{xy}\|+\|\delta p\|
```

Phiên bản F mang hai khoá (c, q): c = `reset_counter` (chỉ đổi ở sự kiện có counter), q = `frame_seq` (tăng ở mọi lần F đổi). Tối đa một sự kiện mỗi chu kỳ T1; c ← (c + 1) mod 256. Sự kiện có counter tiếp theo chờ tới khi PX4 xác nhận sự kiện có counter trước (M14).

| Sự kiện | Vị từ | Phép đổi | (c, q) |
| --- | --- | --- | --- |
| Khoá ENU (ước lượng) | L\_ok trong W\_lock (dưới bảng) | ψ̂\_f ← ψ̂\_lock; p̂\_f chỉnh để giữ vị trí toàn cục; P\_ψψ ← σ²\_ψ,lock, xoá tương quan chéo | F chưa đổi |
| Khoá ENU (áp F′) | 2‖v\_h‖ sin(\|Δψ\|/2) ≤ Δv\_max | ψ\_F′ = ψ̂\_f, p\_F′ = R\_z(Δψ) p\_F (xoay quanh gốc F, một bước) | (c+1, q+1) |
| Trên mặt đất | landed = 1 ∧ ‖ε‖ > 0 | F′ = f̂ | (c+1, q+1) |
| Re-entry giữ bản đồ | cổng M12 đạt | F′ = 𝒯₄(F T\_I^O(x̂⁻) T\_I^O(x̂⁺)⁻¹) (dưới bảng) | (c, q+1) |
| Xoá bản đồ | cổng M12 trượt | {O}, F, f̂, x̂ giữ nguyên; chỉ làm rỗng bản đồ và neo lại hiệp phương sai | không đổi |

Δψ = ψ̂\_f − ψ\_F. 𝒯₄ giữ yaw của Q = F T\_I^O(x̂⁻) T\_I^O(x̂⁺)⁻¹ rồi **tính lại** tịnh tiến để vị trí gốc thân phát ra không đổi; lấy tịnh tiến của Q sau khi bỏ roll/pitch sẽ làm vị trí nhảy tỉ lệ khoảng cách tới gốc bản đồ (100 m, pitch 1° ⇒ 1.75 m). Roll/pitch của Q không vào F; phần đó hiện ra ở tư thế EV như M12 đã chấp nhận (kiểm số: `ci/scripts/tests/test_spec_numeric.py`):

```latex
R_{F'}=R_z\big(\mathrm{atan2}(Q_{21},Q_{11})\big),\qquad p_{F'}=\big(F\,T_I^O(\hat x^-)T_B^I\big)_p-R_{F'}\big(T_I^O(\hat x^+)T_B^I\big)_p
```

Ước lượng khoá ENU đại số từ chuỗi vận tốc LIO ({O}) và Doppler ({E}), không cần từ kế; chỉ dùng thành phần ngang để vận tốc leo/hạ không kéo yaw về 0 (kiểm số: `ci/scripts/tests/test_spec_numeric.py`):

```latex
v_{O,k}=\hat v_k+\hat R_k[\bar\omega_k]_\times\ell_g,\qquad \hat\psi_{lock}=\mathrm{atan2}\Big(\sum_k\big(\Pi_hv_{O,k}\times\Pi_hv_{E,k}\big)_z,\ \sum_k\Pi_hv_{O,k}\cdot\Pi_hv_{E,k}\Big),\quad\Pi_h=\mathrm{diag}(1,1,0),\qquad \sigma_{\psi,lock}\approx\frac{\sigma_v}{\|v_h\|\sqrt{N_{ind}}}
```

```latex
L_{ok}\Leftrightarrow\forall k\in W_{lock}:\ \|v_h\|\ge T20\wedge G_1\wedge G_2\wedge G_3\wedge s_k\ne\mathrm{BLIND}\wedge\neg O6;\quad \mathrm{std}_k\Big(\mathrm{wrapToPi}\big(\angle v_{E,k}-\angle R_z(\hat\psi_{lock})v_{O,k}\big)\Big)\le\sigma_{lock}
```

```latex
\hat p_f^{new}=\hat p_f^{old}+\big(R_z(\hat\psi_f^{old})-R_z(\hat\psi_{lock})\big)(\hat p+\hat R\ell_g)\quad(\text{giữ vị trí anten }R_z(\psi_f)(p+R\ell_g)+p_f);\qquad \text{chưa từng hợp nhất GNSS vị trí: }\ \hat p_f^{new}=z_{gp}-R_z(\hat\psi_{lock})(\hat p+\hat R\ell_g)
```

Nếu điều kiện Δv\_max chưa đạt (ví dụ từ kế bị cô lập từ đầu, |Δψ| > 20°), F′ chờ tới khi xe giảm tốc hoặc hover; trong lúc chờ EV liên tục, `frame_offset` báo ε. Hệ quả khi áp (PX4 không xoay vận tốc, E27/E28):

```latex
\|\Delta y\|=2\|y_{xy}\|\sin\tfrac{|\Delta\psi|}{2},\qquad \|\Delta v\|=2\|v_h\|\sin\tfrac{|\Delta\psi|}{2}\le\Delta v_{\max}
```

**Neo lại hiệp phương sai khi xoá bản đồ** (P′ = J P Jᵀ, ước lượng không đổi). Phần bất định của xe so với {O} chuyển sang f̂; δψ\_v = e\_zᵀ R̂ δθ là sai yaw thế giới của xe:

```latex
\delta\theta'=\delta\theta-\hat R^\top e_z\,\delta\psi_v,\quad \delta p'=0,\quad \delta v'=\delta v-(e_z\times\hat v)\,\delta\psi_v,\quad \delta\psi_f'=\delta\psi_f+\delta\psi_v
```

```latex
\delta p_f'=\delta p_f+R_z(\hat\psi_f)\,\delta p-\big(e_z\times R_z(\hat\psi_f)\hat p\big)\delta\psi_v,\qquad \delta z_t'=\delta z_t-\delta p_z,\qquad \delta b_g',\delta b_a',\delta b_h'\ \text{giữ nguyên}
```

Unit test bắt buộc: hiệp phương sai của vị trí toàn cục R\_z(ψ\_f)p + p\_f, vận tốc toàn cục R\_z(ψ\_f)v, yaw thế giới và AGL p\_z − z\_t không đổi (sai ≤ 1e−9; kiểm số với P ngẫu nhiên có tương quan chéo: `ci/scripts/tests/test_spec_numeric.py`). Sau đó neo dương cả vị trí lẫn trục yaw (tránh suy biến P₆⁻¹ ở T2), EV vẫn qua sàn (M10 đầu mục): P′\_pp ← P′\_pp + σ²\_anchor,p I₃; P′\_θθ ← P′\_θθ + σ²\_anchor,ψ (R̂ᵀe\_z)(R̂ᵀe\_z)ᵀ.

Đẳng thức kiểm: re-entry F′ T\_I^O′ = F T\_I^O (EV liên tục, chỉ sai phần roll/pitch bị 𝒯₄ bỏ); xoá bản đồ không đổi F, T\_I^O.

### M11. Chất lượng LiDAR, phán quyết gói và chế độ L6

T2 tính Q₁–Q₅, s và giữ thang chất lượng; T1 tính Q₆, STALE và giữ chế độ L6. N\_v: số điểm qua U\_j; N\_in = |ℐ|; r = rank(Λ̃).

```latex
Q_1: N_{in}\ge N_{blind};\quad Q_2: \min_k\rho_k\ge1;\quad Q_3: \frac{N_{in}}{N_v}\ge\eta_{in};\quad Q_4: s\le\max\Big(s_{good},\ \frac{\chi^2_{N_{in}-6,\,0.99}}{N_{in}-6}\Big);\quad Q_5,\ Q_6\ \text{(M6, M8)}
```

Thang chất lượng môi trường (T2, mỗi scan; xét từ trên xuống):

```latex
c_k=\begin{cases}\mathrm{BLIND}&\neg Q_1\ \vee\ \max_k\rho_k<\rho_{lo}\\ \mathrm{GOOD}&Q_2\wedge Q_3\wedge Q_4\\ \mathrm{DEGRADED}&\text{còn lại}\end{cases}\qquad \mathrm{GOOD}\succ\mathrm{DEGRADED}\succ\mathrm{BLIND}
```

```latex
s_k=\begin{cases}c_k & c_k\prec s_{k-1}\ \ (\text{hạ cấp ngay})\\ c^* & c_j\succeq c^*\ \forall t_j\in[t_k-T_h,t_k],\ c^*\succ s_{k-1}\ \ (\text{nâng cấp})\\ s_{k-1}&\text{còn lại}\end{cases}
```

Phán quyết từng gói, **không** nằm trong thang trên: T2 bỏ gói khi ¬Q₃ ∨ ¬Q₅ ∨ s > s\_max; T1 NACK khi STALE ∨ ¬Q₆. Mọi gói bị bỏ đều tính vào tỉ lệ NACK (M13). T1 dùng gói khi s\_k ∈ {GOOD, DEGRADED}; BLIND không gửi gói.

Chế độ L6 (T1 giữ), n\_ins là số scan đã chèn kể từ khởi tạo hoặc xoá bản đồ:

```latex
L6=\begin{cases}\mathrm{BOOTSTRAP}&n_{ins}<K_{boot}\\ \mathrm{BLIND}&s_k=\mathrm{BLIND}\\ \mathrm{PROBATION}&\text{sau BLIND: }s_k\succeq\mathrm{DEGRADED}\ \text{lần đầu, hoặc }N_v\ge N_{blind}\ \forall t_j\in[t_k-T_h,t_k];\ \text{tới khi M12 quyết định}\\ \mathrm{MAINTAIN}&s_k\in\{\mathrm{GOOD},\mathrm{DEGRADED}\}\end{cases}\qquad(\text{xét từ trên xuống})
```

Nhánh thứ hai của PROBATION tách "LiDAR có lại" khỏi "khớp được bản đồ cũ": sau khi mất LiDAR mà xe đã sang vùng chưa có trong bản đồ, scan có đủ điểm hợp lệ (N\_v, không phụ thuộc bản đồ) nhưng không có inlier (¬Q₁) nên s\_k kẹt BLIND và không gói nào được gửi. Đủ N\_v liên tục T\_h ⇒ PROBATION ⇒ M12 thử khớp với bản đồ cũ; trượt ⇒ xoá bản đồ (M10) ⇒ BOOTSTRAP gieo lại. Không thêm tham số (mô phỏng: `test_spec_m9_terrain_m11_bootstrap.py`).

**BOOTSTRAP:** chỉ hạt (scan đầu khi n\_ins = 0) được chèn thẳng theo tư thế T1; các scan tới K\_boot đăng ký L3 bình thường (cần ACK) nhưng bỏ qua bộ đệm ứng viên. Trong BOOTSTRAP, scan không được ACK (BLIND, bị bỏ hoặc NACK) ⇒ làm rỗng bản đồ và chèn thẳng scan đó làm hạt mới, n\_ins ← 1: một hạt thưa (dưới 5 điểm lân cận cho mọi mặt phẳng) không thể khoá bản đồ mãi ở BLIND (mô phỏng: `test_spec_m9_terrain_m11_bootstrap.py`). Sau BOOTSTRAP, điểm mới phải tĩnh N\_prom scan liên tiếp mới vào bản đồ. Vật động đã lọt bản đồ: baseline chấp nhận, tiêu chí là trôi nằm trong ngân sách (S06); chỉ bật ray-cast đếm miss khi S06/ENV-B vượt ngân sách trôi.

### M12. Re-entry

Độ lệch tương đối xe – bản đồ lấy từ hiệp phương sai thật của T1: tại scan GOOD cuối (t₀) nhân bản tư thế ξ₀ (ma trận 27×27 cấp phát tĩnh cố định; ξ₀ làm mới tại mỗi scan GOOD đã ACK; khối 6 chiều chỉ kích hoạt khi vào BLIND/PROBATION; giữ bất biến F10), nên phản ánh đúng nguồn đang dẫn (GNSS, OF hay chỉ IMU):

```latex
\Sigma_{rel}=J_{rel}P_{aug}J_{rel}^\top,\quad J_{rel}=\frac{\partial(\xi\boxminus\xi_0)}{\partial(\delta x,\delta\xi_0)},\qquad \sigma_{rel}=\sqrt{\lambda_{\max}\big(\Sigma_{rel,pp}\big)},\qquad \text{biên planner}=T23\cdot\sigma_{rel}
```

Hàm cấu trúc D(W) chỉ còn làm chuẩn đối chiếu khi test (NEES của Σ\_rel). Khi có lại: khớp quét với bản đồ cũ cho Δ = (Δψ, Δp). Giữ bản đồ khi và chỉ khi:

```latex
\sigma_{rel}\le\frac{T22}{3}\ \wedge\ \|\Delta p\|\le3\sigma_{rel}\ \wedge\ \ell\,|\Delta\psi|\le3\sigma_{rel}\ \wedge\ c(\Delta)=\mathrm{GOOD}
```

Giữ ⇒ Δ vào bộ lọc như M8, F hấp thụ theo M10; không giữ ⇒ xoá bản đồ theo M10 (không đổi khung). Khối 6 chiều tắt ngay sau quyết định.

### M13. Thời gian, luồng và phép đo trễ

**Miền thời gian.** Dữ liệu từ FC dùng dấu thời gian phía PX4 (`timestamp_sample` nếu bản tin có, ngược lại `timestamp`; `DistanceSensor` chỉ có `timestamp`). Trong PX4 1.18 (`226db56`, ADR-0002), `SensorGps` có cả `timestamp` và `timestamp_sample`, trong đó `VehicleGPSPosition` đã trừ sẵn `SENS_GPS*_DELAY` (hoặc gán mốc PPS) vào `timestamp_sample`: dùng `timestamp_sample` với τ\_G = 0 khi `timestamp_sample > 0` và `timestamp_sample ≠ timestamp` (khớp `EKF2.cpp:2648`), chỉ trừ τ\_G trên `timestamp` nếu driver chưa bù. Trên phần cứng thật (`UXRCE_DDS_SYNCT = 1`), `uxrce_dds_client` tự dịch `timestamp`/`timestamp_sample` của `/fmu/out/*` sang đồng hồ UTC của Agent và dịch ngược `/fmu/in/*` về PX4 HRT — `odom_ros` không cộng θ̂ lần thứ hai, chỉ ánh xạ Agent UTC ↔ `CoreTimeNs` (PTP) và theo dõi `estimated_offset` trên `/fmu/out/timesync_status` (`source_protocol == SOURCE_PROTOCOL_DDS`) để phát hiện TSD. Trong SITL Gazebo (`UXRCE_DDS_SYNCT = 0`), Gazebo `/clock` (`use_sim_time = true`) là nguồn đồng hồ duy nhất (không dịch offset):

```latex
t_m=t_m^{PX4}+\hat\theta\ \ (\text{GNSS: }t_m=t_m^{PX4}-\tau_G+\hat\theta),\qquad \mathrm{TSD}_{enter}\Leftrightarrow|\hat\theta_k-\hat\theta_{k-1}|>5\,\mathrm{ms},\qquad \mathrm{TSD}_{exit}\Leftrightarrow|\hat\theta_k-\hat\theta_{k-1}|\le1\,\mathrm{ms}\ \ \forall t_k\in[t-T_{exit},t]
```

Trong TIME\_SYNC\_DEGRADED: ngừng hợp nhất mọi nguồn từ FC (GNSS, baro, từ kế, OF, ToF), vẫn phát EV, health DEGRADED.

**Lệch LiDAR – IMU** (S15): giám sát offset của ptp4l và ước lượng trễ giữa tốc độ quay suy từ scan và gyro:

```latex
|o_{ptp}|\le T08,\qquad \hat\tau_{LI}=\arg\max_\tau\ \mathrm{corr}\big(\omega_{scan}(t),\ \omega_{gyro}(t+\tau)\big),\qquad \text{cờ}\Leftrightarrow|\hat\tau_{LI}|>\tau_{LI,\max}
```

**Luồng.** T1 chạy theo sự kiện mỗi mẫu IMU (200 Hz), EV hạ xuống 50 Hz: T1 đẩy bản tin EV vào SPSC, luồng ROS I/O publish (T1 không gọi API ROS; ADR-0001). T2 xử lý mỗi scan (không chờ đuôi IMU vì đã bỏ lọc zero-phase). Watchdog là luồng riêng chạy theo timer đơn điệu, nên bắt được cả ca đứt hẳn IMU:

```latex
t_{now}-t_{last\_imu}>3\,dt_{IMU}\ (15\,\mathrm{ms})\Rightarrow\mathrm{DEGRADED},\qquad t_{now}-t_{last\_imu}>100\,\mathrm{ms}\Rightarrow\text{ngừng phát EV}
```

**FAIL — mất cả ba nguồn định vị ngang (ADR-0001, chủ dự án chốt 2026-12-05).** LiDAR, GNSS, OF được hợp nhất **đồng thời** trong T1 (M8, M9): mọi phép đo qua cổng đều vào bộ lọc, trọng số theo hiệp phương sai; nguồn nào không hợp lệ hoặc bị cô lập thì bị loại, các nguồn còn lại tiếp tục. Thiếu một hoặc hai trong ba vẫn phát EV với σ thật. Chỉ khi cả ba cùng mất:

```latex
t_{last}=\max\{t_m\ \text{của phép đo L, G, F đã được hợp nhất}\},\qquad \mathrm{FAIL\ (vào)}\Leftrightarrow t-t_{last}>T_{fresh}+T_{deb}
```

t là mốc mẫu IMU hiện tại của T1. T\_fresh (`t_source_fresh`) là tuổi tối đa để một phép đo còn tính là có; T\_deb (`t_fail_debounce`) là thời gian mất liên tục trước khi báo (ADR-0006). Vào FAIL: ngừng phát EV, phát sự kiện FAIL (health + MCAP + đổ Tầng 2); trễ báo tối đa T\_fresh + T\_deb + dt\_IMU. T\_fresh phải lớn hơn chu kỳ cộng độ trễ giao của nguồn chậm nhất, nếu không nguồn đó một mình không giữ được EV.

Một nguồn chỉ được tính là còn khi T1 thật sự hợp nhất phép đo của nó: qua V\_of hoặc cổng GNSS, qua χ² (M9), không bị cô lập (M11) và không ở TIME\_SYNC\_DEGRADED. Chất lượng môi trường s\_k hay V\_of đúng mà mọi phép đo bị loại thì nguồn đó không cung cấp định vị; nếu không đòi điều này, FAIL không bao giờ vào được và cũng có thể thoát FAIL mà không có phép đo nào.

Ngừng EV là có chủ đích: EKF2 mất nguồn ngang và PX4 vào failsafe theo tham số của nó; odom không tự kéo dài EV bằng tích phân IMU. T\_deb (TREO) chỉ để lọc một mẫu nhiễu, không phải để kéo dài bay mù.

**Thoát FAIL (chủ dự án chốt 2026-12-05: được phát lại).** T1 vẫn lan truyền IMU và vẫn nhận phép đo trong FAIL, chỉ không phát EV. Một *chuỗi* là các phép đo được hợp nhất (của bất kỳ nguồn nào) có t\_m tăng dần, khoảng cách liên tiếp không quá T\_fresh; t\_run là t\_m đầu chuỗi:

```latex
\mathrm{FAIL\ (thoát)}\Leftrightarrow t_{last}-t_{run}\ge T_{deb}\ \wedge\ t-t_{last}\le T_{fresh}\ \Rightarrow\ \text{phát lại EV với }\sigma\text{ thật, phát sự kiện FAIL\_CLEARED (health + MCAP)}
```

Một phép đo đơn lẻ không bao giờ thoát được FAIL. Lúc vào FAIL chuỗi được xoá. Trước phép đo đầu tiên trạng thái là FAIL (chưa phát EV). Phép đo đến trễ có t\_m ≤ t\_last không đổi t\_last, t\_run. Điều kiện vào và thoát được xét ở mọi bước IMU trực tiếp của T1, kể cả khi không còn phép đo nào đến. Chỉ t\_last và t\_run cập nhật khi phép đo được hợp nhất lần đầu. Phát lại OOSM không đổi t\_last, t\_run hay FAIL; checkpoint Tầng 2 (M16) lưu (t\_last, t\_run, FAIL).

Odom không đổi F và không tăng counter khi thoát FAIL; PX4 tự reset vị trí về EV khi EV có lại sau timeout và tăng `xy_reset_counter` của nó (E28, `ev_pos_control.cpp`); M14 coi đó là reset của PX4 về cùng F. Chỉ OF trở lại thì σ vị trí vẫn lớn như đã lan truyền. Chưa kiểm: PX4 có tự rời chế độ failsafe khi EV có lại hay không (SITL, M4).

**Phát lại OOSM.** Bộ đệm lưu (x̂, P) mỗi bước IMU và **mọi phép đo** trong T\_rep (200 mục ở 200 Hz):

```latex
\text{nhận}\Leftrightarrow t_{now}-t_m\le T_{rep}=1\,\mathrm{s}\ \wedge\ t_m\ge t_{event};\qquad \text{mỗi chu kỳ phát lại đúng một lần từ } t_0=\min_m t_m\ \text{tới } t_{now}
```

t\_event là thời điểm sự kiện khung hoặc xoá bản đồ gần nhất; phép đo cũ hơn bị bỏ (không phát lại vượt ranh giới). Gói LiDAR đã ACK: ACK không thu hồi, áp lại như đã lưu (M8).

**Bố cục vòng phát lại (ADR-0005).** Vòng trạng thái 201 mục (200 khoảng của T\_rep cộng mốc đầu); vòng IMU, gói LiDAR và phép đo FC tách riêng theo kiểu; tổng không quá 740 000 B. Trạng thái của cổng FC (khoá ENU, cô lập từ kế, cửa sổ G₁–G₃, đếm re-acquire) phải khôi phục được cùng snapshot, vì phát lại chạy lại cổng cho phép đo FC; thiết kế M9 phải chứng minh nó nằm trong ngân sách này.

**Hàng đợi T1 ↔ T2.** Hàng đợi scan đầy thì producer bỏ scan mới đến và đếm; T2 khi nhận thấy hơn một scan chờ thì bỏ các scan cũ, giữ scan mới nhất. Mọi scan bị bỏ tính vào tỉ lệ NACK. T06 là thời gian chờ ACK tính từ lúc gửi gói; tỉ lệ (NACK + TIMEOUT + gói T2 tự bỏ) > η\_nack trong 10 s ⇒ LIDAR DEGRADED. Trễ t\_e → gói sẵn sàng chỉ gồm thời gian xử lý T2 (p99 mục tiêu T\_T2).

### M14. Đồng bộ setpoint với PX4

Đích giữ trong {O} (né vật cản cần toạ độ theo bản đồ). Đổi sang PX4 bằng phiên bản F mà khung cục bộ PX4 đang dùng, F\_PX4. `xy_reset_counter` của PX4 là counter riêng của PX4: nó tăng cả khi odom đổi counter EV lẫn khi PX4 tự reset (EV có lại sau gián đoạn hoặc sau FAIL, E28), nên chỉ so **lần tăng**, không so giá trị với c của odom. Mỗi lần PX4 reset xy, EKF2 đặt vị trí theo mẫu EV nó đang dùng (\~120–160 ms sau khi gửi). Odom không biết chính xác mẫu nào được dùng, nên các sự kiện có counter được **xếp hàng**: tối đa một sự kiện có counter đang chờ xác nhận, sự kiện sau chỉ phát khi đã thấy lần tăng ứng với sự kiện trước. Như vậy mỗi lần tăng ứng với đúng một ứng viên, không cần ghép theo thời gian (hai sự kiện trong 150 ms sẽ ghép nhầm; mô phỏng: `ci/scripts/tests/test_spec_m14_sync.py`):

```latex
y_{sp}^{PX4}=F_{(c_{ack},\,q^*)}\,x_{sp}^{O},\quad q^*=\max\{q:(c_{ack},q)\ \text{tồn tại}\};\qquad \text{xy\_reset\_counter tăng}\ \Rightarrow\ c_{ack}\leftarrow\begin{cases}c_{pend}&\text{có sự kiện có counter đang chờ (rồi xoá chờ)}\\ c_{ack}\ \text{(giữ)}&\text{không có: PX4 tự reset về cùng F}\end{cases}
```

- c\_pend là counter c+1 đã gửi trong EV mà chưa thấy lần tăng nào sau thời điểm gửi. F\_PX4 luôn là phiên bản **mới nhất** mang c\_ack, nên sự kiện không counter (c, q+1) xảy ra trong lúc chờ (ví dụ re-entry ngay sau khi gửi c+1) vẫn có hiệu lực sau khi xác nhận, không bị phiên bản đã chờ ghi đè.
- Giới hạn đã biết: nếu PX4 tự reset theo mẫu cũ đúng trong \~160 ms sau khi gửi c+1, lần tăng đó bị ghép với c\_pend; lần tăng do counter EV ngay sau đó không còn sự kiện chờ nên giữ c\_ack. F\_PX4 sai tối đa một khoảng trễ reset (\~160 ms); planner thấy đích dịch trong khoảng đó.
- Sự kiện không counter (c, q+1) dùng ngay: khung cục bộ của PX4 không đổi, đích dịch ≤ 3σ\_rel là sửa sai thật; planner replan có giới hạn jerk.
- Phiên bản F và `map_frame_changed{seq = q}` phát trong cùng một chu kỳ T1.

Đứng: lệch z ghép theo `timestamp_sample` (nội suy z\_F tại thời điểm của PX4), khởi tạo lại khi `z_reset_counter` đổi:

```latex
o_k=z^{PX4}(t_k)-z^F(t_k),\quad \hat o_k=\hat o_{k-1}+\alpha(o_k-\hat o_{k-1}),\ \alpha=1-e^{-\Delta t/\tau_z};\qquad z_{sp}^{PX4}=z_{sp}^F+\hat o_k,\qquad |e_z|\approx|\dot o|\,\tau_z
```

Phân chia cảm biến T1 ↔ EKF2 (tham số theo hồ sơ kế hoạch rev 7.5 và `px4_config/1.18/params.yaml`: `EKF2_EV_CTRL` = 15, `EKF2_HGT_REF` = 0, `EKF2_EV_DELAY` = 0, `EKF2_GPS_CTRL` = 2, `EKF2_OF_CTRL` = 0, `EKF2_RNG_CTRL` = 0, `EKF2_MAG_TYPE` = 5, `EKF2_BARO_CTRL` = 1, `EKF2_EV_NOISE_MD` = 0): xy và yaw chỉ qua EV; z ở EKF2 lấy baro làm gốc cộng độ cao GNSS và EV (lưu ý PX4 1.18 ADR-0002: với `EKF2_GPS_CTRL` = 2, `odom_ros` ở M2 phải gửi `VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN` để EKF2 khởi tạo gốc toàn cục trước khi hợp nhất độ cao GNSS). Baro dùng ở cả hai nơi trên trục z là quyết định đã chấp nhận, bù bằng ô\_k. Theo QĐ-18 không thiết kế cho ca máy tính đồng hành chết.

### M15. Sổ ngưỡng

Chỉ duyệt khi giá trị suy ra được từ toán, datasheet hoặc ngân sách đã chốt (định vị 0.05 m, bám 0.25 m, vận hành 10 m/s). Giá trị TREO dùng để phát triển, kết quả test dựa trên nó chỉ là chẩn đoán. Ngưỡng TREO chốt trên bộ dữ liệu chỉnh, kiểm trên bộ đánh giá riêng (held-out).

| Ngưỡng | Giá trị | Căn cứ | Trạng thái |
| --- | --- | --- | --- |
| Cổng χ² | χ²(m, 0.99); NIS 6 bậc = 16.81 | Loại oan 1 %; 10 Hz ⇒ \~1 gói/10 s < η\_nack | DUYỆT |
| Bội số 3σ | inlier, T23, re-entry, T24 | Gauss 99.73 %/trục; hiệu lực khi Q4, NEES đạt | DUYỆT |
| r\_min, r\_max, σ\_ang | 0.1 m, 100 m, 0.15° | Datasheet; kiểm bằng công cụ thống kê | DUYỆT |
| T08 (PTP) | ≤ 0.1 ms | 20 m/s × 0.1 ms = 2 mm; 100 m × 5 rad/s × 0.1 ms = 5 cm < 0.26 m | DUYỆT |
| T09, bước nhảy TSD | 5 ms | 10 m/s × 5 ms = 0.05 m = ngân sách | DUYỆT |
| T\_rep | 1 s | Dư ≥ 6× trễ xấu nhất; 0.74 MB; \~1–2 ms/lần (đo trên Orin) | DUYỆT |
| jam/spoof | 3 | Mã Detected của PX4 | DUYỆT |
| Q\_c; γ | Allan; công thức WGS84 (M2) | Phương pháp chuẩn; thay hằng 9.80665 | DUYỆT |
| Dừng IEKF | ‖(ℓΔθ, Δp)‖ < 1 cm | 1/5 ngân sách định vị | DUYỆT |
| λ\_ref; ρ khoá | 3600 m⁻²; ρ ≥ 1 | Ngân sách 0.05 m ở 3σ cho một quét | DUYỆT |
| k\_H | 1.345 | Hiệu suất 95 % khi nhiễu Gauss | DUYỆT |
| Kiểm đơn vị gia tốc | ‖a‖ ∈ \[γ − 1, γ + 1\] m/s² khi đứng yên | Chịu bias xuất xưởng MEMS; vẫn bắt được nhân 9.81 hai lần | DUYỆT |
| H\_stand | > r\_lim = 1.5 m | Mặt đất luôn ngoài r\_lim với mọi hướng | DUYỆT |
| T20 | σ\_v/σ\_ψ (công thức); 3 m/s | σ\_ψ ≈ σ\_v/‖v\_h‖ | Công thức DUYỆT; số TREO (σ\_v máy thu, mục tiêu 1°) |
| N\_blind | 25 (khoảng 20–25) | Chủ dự án chốt khoảng; giữ S04/ENV-A | TREO |
| s\_max | 4 | — | TREO: phân phối s trên dataset |
| ρ\_lo; η\_in | 0.1; 0.6 | — | TREO: ROC, dữ liệu ghép sai |
| N\_it; T\_T2 | 4; p99 ≤ 50 ms | — | TREO: đo trên Orin |
| κ, ε\_Π | 0.1; 0.1 m | Quy ước FAST-LIO | TREO |
| s\_vox (d\_assoc = ½ s\_vox); L1 voxel, số điểm | 0.3–0.5 m; 2–5k điểm/scan | — | TREO |
| T22 | 0.6 m | — | TREO: đo vùng hội tụ ở M1 |
| τ\_z | 5 s | Nhiễu trắng cho tối ưu \~0.5 s | TREO: phổ lệch z E19–E22 |
| σ\_P3; W\_2,full; N\_reacq | —; 5–10 s; 5 | dốc nhỏ nhất = 3σ\_P3/W\_2 | TREO: log GNSS thật |
| σ\_B, σ\_dip; σ\_m; W\_m, τ\_c | —; 5°; 5 s, — | — | TREO |
| N\_t (bậc địa hình); d\_min/max, c\_min, q\_min, f\_max | — | — | TREO |
| K\_boot; N\_prom | 3–5; 5–8 | — | TREO |
| Δv\_max (áp F′ khoá ENU); W\_lock | —; 5 s | — | TREO |
| σ\_EV,min, σ\_EV,vmin, σ\_EV,ψmin | ≥ sàn EKF2 | — | TREO |
| T\_exit; τ\_LI,max | 5 s; 1 ms | — | TREO |
| T06; η\_nack; T\_h | 40 ms; 10 %; 1 s | Kế thừa rev 7.1 | TREO |
| T21; k\_sat; L7 đứng yên | 3 m; 0.95; 0.02 rad/s, 2 s | Kế thừa | TREO |
| Mặt nạ: ô góc, W\_c, h\_min, r\_lim, Δr\_veil, θ\_exc; IoU | —, \~1 s, 0.9, 1.5 m, —, —; 0.95 | — | TREO: kích thước vòng bảo vệ |
| Biên z vùng bản đồ | bất đối xứng theo FOV (− 7° … + 52°) | Kiểm datasheet Mid-360S | TREO: cách lắp LiDAR |
| c\_H (nhất quán Huber) | 0.8214 | E\[w z²\] = P(\|Z\| ≤ k\_H) khi nhiễu Gauss | DUYỆT |
| s\_good | 2.0 | Dung sai mô hình σ | TREO: phân phối s trên dataset |
| σ\_anchor,p; σ\_anchor,ψ | 1e−3 m; 1e−4 rad | ≪ ngân sách 0.05 m; chỉ giữ P xác định dương | DUYỆT |
| σ\_lock (phân tán góc khoá ENU) | — | — | TREO |
| Định mức log Q; ngưỡng FIFO; trần sự cố | 10 GB; 8.5 GB; 3 GB | Chủ dự án chốt; Tầng 1 đủ \~39 h | DUYỆT |
| Cửa sổ Tầng 2; RAM; T\_fsync | 30 s \[−20 s, +10 s\]; ≤ 128 MB; 1–2 s | Chủ dự án chốt; 30 s × \~1.6 MB/s ≈ 50 MB < 128 MB | DUYỆT |
| CPU T\_log; B₁ Tầng 1 | ≤ 5 % một nhân; ≤ 0.8 MB/s | — | TREO: đo trên Orin ở M0/M5 |
| T\_stall, N\_ring; ε\_replay | — | — | TREO |
| σ\_range; θ\_vib; d\_max kNN | —; —; — | M5, M6 (ADR-0005) | TREO: datasheet, phổ rung, dataset |
| Hệ số nới Q khi đứt IMU; khi bão hoà | —; — | M3 (ADR-0005) | TREO |
| T\_fresh (tuổi phép đo còn tính là có); T\_deb (mất liên tục trước khi FAIL) | —; — | M13 (ADR-0006): hai tham số riêng; T\_deb chỉ lọc nhiễu, không kéo dài bay mù | TREO |

### M16. Ghi log, hộp đen và giám sát

**Nguyên tắc bất biến**

- **Cách ly luồng nóng (F8, F10, F13, F16):** T1 và T2 không ghi đĩa, không khoá mutex, không format chuỗi, không cấp phát động. Mọi bản ghi đi qua SPSC ring tĩnh sang luồng `T_log` (SCHED\_OTHER, ưu tiên thấp, ghim nhân khác T1).
- **Không chặn ngược:** ring đầy hoặc đĩa nghẽn ⇒ bỏ bản ghi và tăng `log_drop_count`; T1, T2, EV không bao giờ chờ.
- **Định dạng:** MCAP cho cả 3 tầng (thư viện C++ không phụ thuộc ROS trong lõi; mở bằng Foxglove; phân đoạn chống hỏng file).
- **Chống mất điện:** xoay phân đoạn mỗi 60 s hoặc 50 MB, `fsync` mỗi T\_fsync ∈ \[1, 2\] s.

```latex
\text{dữ liệu mất khi sập nguồn}\le T_{fsync};\qquad N_{ring}\ge R_{rec}\,T_{stall}\ \ (R_{rec}:\ \text{bản ghi/s},\ T_{stall}:\ \text{thời gian nghẽn đĩa phải chịu mà không bỏ bản ghi})
```

**Ba tầng dữ liệu**

| Tầng | Khi bật | Nội dung | Ngân sách |
| --- | --- | --- | --- |
| 1 — Telemetry | Mọi chuyến | Boot Header; luồng T1 50 Hz; luồng T2 10 Hz; innovation theo sự kiện; sự kiện rời rạc | ≤ 0.8 MB/s (ước lượng \~0.06 MB/s) |
| 2 — Hộp đen RAM | Mọi chuyến | Vòng 30 s dữ liệu thô đủ tái hiện L1 lockstep: điểm dạng cầu nén \~8 B/điểm (\~1.6 MB/s), IMU 200 Hz, bản tin FC thô | RAM tĩnh ≤ 128 MB (\~60–90 MB); 0 MB/s đĩa lúc thường |
| 3 — Full raw | Bay đánh giá, dataset, hiệu chỉnh | Tầng 1 + PointCloud2, Imu, px4\_msgs, GNSS thô RAWX/SFRBX cho PPK (D-e) + manifest SHA256 | Theo cảm biến |

Trường bắt buộc của Tầng 1:

- **Boot Header (đầu mỗi file):** commit git + cờ dirty, cờ biên dịch và kiến trúc CPU, `airframe_id`, `lidar_serial`, SHA256 của `body_mask.yaml`, `extrinsics.yaml` và cấu hình M15, bản đọc lại `px4_config` từ FC, gốc (φ₀, h₀, γ).
- **T1 (50 Hz, đồng nhịp EV):** t\_orin, t\_px4, θ̂, o\_ptp; x̂; F(c, q) và ε; đường chéo P (21) + σ\_rel; Σ\_p, Σ\_v, σ\_ψ gửi PX4; o\_k, ô\_k; `t1_step_us`, `oosm_replay_us`, độ sâu SPSC, `log_drop_count`, health bitmask.
- **T2 (10 Hz):** scan\_id, t\_start, t\_end, `t_t2_proc_ms`, `t_ack_wait_ms`; N\_raw, N\_masked, N\_r\_lim\_leak, N\_v, N\_in; Q₁–Q₆, s, ρ\_k, α\_k, i\*, ‖Δ\_IEKF‖, ‖Δ\_stale‖, NIS, ACK/NACK + lý do, c\_k, s\_k, chế độ L6, n\_ins, % bể tĩnh L5.
- **Innovation cảm biến phụ (theo sự kiện đo):** t\_m, t\_rx, source\_id, ν, NIS, bitmask cổng (G₁–G₃, χ², M\_ok, V\_rng, V\_of), ACCEPT/REJECT + mã lý do.
- **Sự kiện rời rạc:** mọi chuyển trạng thái (L6, s\_k, TSD, cô lập/phục hồi nguồn), mọi sự kiện khung (khoá ENU, re-entry, xoá bản đồ, landed, reset z\_t), đứt UDP, bỏ scan.

**Kích hoạt đổ Tầng 2** (ghi \[−20 s, +10 s\] thành gói MCAP gắn cờ sự cố, cooldown 30 s): xoá bản đồ; BLIND bất thường; ≥ 3 scan NACK/STALE/CHI2 liên tiếp; TIME\_SYNC\_DEGRADED; EV gap > 100 ms; bão hoà IMU (O6); cô lập GNSS hoặc từ kế; đứt UDP Livox; PX4 failsafe hoặc chuyển mode khẩn; đánh dấu thủ công từ GCS.

**Quản lý dung lượng** (Q = 10 GB dành cho log trên Orin):

```latex
\text{tổng}\ge0.85\,Q\Rightarrow\text{xoá FIFO chuyến thường cũ nhất};\qquad \text{thư mục sự cố}\ge3\,\mathrm{GB}\Rightarrow\text{cảnh báo health, chỉ lúc đó FIFO trong gói sự cố};\qquad T_{T1}\approx\frac{0.85\,Q}{B_1}\approx\frac{8.5\,\mathrm{GB}}{0.06\,\mathrm{MB/s}}\approx39\,\mathrm h
```

Gói sự cố không bị vòng quay chuyến thường xoá.

**Giám sát trực tuyến**

- Trong Orin: `/odom/health_summary` 1–2 Hz: L6, s\_k, health bitmask, p99 T2, o\_ptp, θ̂, N\_r\_lim\_leak, % bể L5, % định mức 10 GB, `log_drop_count`, số gói sự cố.
- Xuống GCS: gói 1 Hz (health bitmask, L6, s\_k, `log_drop_count`, cờ sự cố). **Đường đi chưa chốt (TREO):** bản tin này không tự có trên liên kết radio; phương án cần kiểm là MAVLink từ Orin qua FC (forwarding) và băng thông radio. File MCAP tải qua Wi-Fi/Ethernet sau khi hạ cánh.

**Hậu kiểm (`odom_tools/log_analyzer`):** báo cáo 1 trang sau chuyến; nạp gói Tầng 2 vào L1 lockstep. Phạm vi (ADR-0001): Tầng 1 ghi đủ `LidarInfoPacket` (Λ, η, T_lin, scan_id, s, Q₁–Q₅; ~3.4 KB/s) nên **T1** phát lại được từ checkpoint 5 s. Checkpoint đủ để T1 tái hiện bit-for-bit gồm (x̂, P 27×27, F, L6, s\_k), **cả vòng OOSM** ((x̂, P) mỗi bước IMU và mọi phép đo trong T\_rep, 0.74 MB, M15) và prior T̄, P₆ của mọi scan\_id đang chờ ACK (M8): thiếu chúng thì phép đo trễ qua mốc checkpoint và quyết định STALE bị xử lý khác. Vòng RAM Tầng 2 giữ ~7 checkpoint (~5 MB); thời gian chụp trong T1 đo ở WP-M0-07; **T2** chỉ phát lại bit-for-bit từ đầu chuyến hoặc khi có ảnh chụp bản đồ (dung lượng đo ở WP-M0-05). Tái hiện **bit-for-bit chỉ khi cùng binary (commit + cờ biên dịch trong Boot Header) và cùng kiến trúc** (aarch64 Orin); khác kiến trúc (FMA, vector hoá khác) thì so theo dung sai ‖Δx‖ ≤ ε\_replay (TREO).

## ICD

Mỗi giao diện có một kiểu dữ liệu, một chủ, đơn vị và khung rõ ràng. Gia tốc Livox đổi g → m/s² đúng một lần trong `livox_driver` (biên ROS); đổi khung và kiểu ở `odom_ros`; lõi `odom_core` chỉ thấy SI và khung nội bộ. L1/L1a chạy trong `odom_core`.

| Giao diện | Kiểu | Trường chính | Tần số | Khung / đơn vị | Kiểm tra bắt buộc tại biên |
| --- | --- | --- | --- | --- | --- |
| Livox → adapter | `sensor_msgs/PointCloud2` do node `livox_driver` phát (không CustomMsg), trường | t\_ns (PTP; các điểm trong gói cách đều theo time\_interval 0.1 µs), x, y, z, range, azimuth, elevation (FLU), reflectivity, tag, cờ no-return, cờ đứt UDP | 10 Hz | Khung LiDAR, m | Chỉ nhận time\_type PTP (khác thì t = 0, bị loại); t tăng đơn điệu; đứt UDP ⇒ đánh dấu scan |
| Livox IMU → adapter | `sensor_msgs/Imu` do node `livox_driver` phát (m/s², thời gian PTP) | angular\_velocity, linear\_acceleration | 200 Hz | Khung IMU của Mid-360S; m/s² | ‖a‖ ∈ \[γ − 1, γ + 1\] m/s² khi đứng yên (M15) |
| adapter → core: `ImuSample` | C++ struct | t\_ns, ω, a, dt, cờ clipping 3 trục, full-scale (nguồn FC: ω = Δθ/dt, a = Δv/dt) | 200 Hz | Khung IMU, SI | dt > 0; dt > 20 ms là đứt IMU (M3, ADR-0005) |
| adapter → core: `ScanFrame` | C++ struct | t\_start, t\_end (ns), điểm thô {r, a, e, t\_off, refl, tag, cờ}; L1/L1a làm trong core | 10 Hz | Khung LiDAR, SI | t\_end − t\_start ≈ 100 ms |
| T2 → T1: `LidarInfoPacket` | SPSC queue | scan\_id, t\_end, Λ 6×6, η 6 (có trọng số Huber), T\_lin, α 6 hướng, N\_in, s, Q₁–Q₅, `median_range_m` (ℓ) | 10 Hz | {O}, SI | H đối xứng, bán xác định dương |
| T1 → T2: `LidarPosteriorAck` | SPSC queue | scan\_id, hậu nghiệm tại t\_end, ACK / NACK + lý do (STALE, CHI2, LIDAR\_ISOLATED, MAP\_CLEARED) | 10 Hz | {O} | Mỗi scan\_id đúng 1 Ack |
| core → PX4: EV | `px4_msgs/VehicleOdometry` | pose\_frame NED, vị trí, quaternion, vận tốc, phương sai, reset\_counter, `timestamp_sample` | 50 Hz; gián đoạn bằng thời gian đứt liên kết (S14b, E28) | F (NED), SI | Tham số EKF2 (EV\_CTRL, HGT\_REF, GPS\_CTRL, MAG\_TYPE…) theo hồ sơ kế hoạch rev 7.5; Σ có sàn (M10) |
| core → planner | `map_frame_changed`, `lio_quality`, `lio_outage_sigma`, `global_sigma`, `enu_state` | Theo SPEC §11 + §chất lượng | 1–10 Hz | F | seq tăng dần |
| Công cụ → core: mặt nạ thân | `body_mask.yaml` | version, airframe\_id, lidar\_serial, ngày, lưới góc (bước φ, θ), ô lõi, ô viền kèm r̄\_b, nguồn (sitl / real), báo cáo xác thực | Mỗi lần lắp ráp | Khung LiDAR | Không khớp serial / airframe thì từ chối nạp, báo health |
| Công cụ → core: ngoại vi | `extrinsics.yaml` | T\_B^I, T\_L^I (nhà sản xuất), T\_S^I cho OF/ToF, Π\_of, b\_S, ℓ\_g, ℓ\_of, ngoại tham IMU FC, độ lệch thời gian | Mỗi lần lắp ráp | SI | Như trên |

**Đồng bộ thời gian:** Orin là PTP master cho LiDAR (≤ 0.1 ms); Orin ↔ FC qua timesync uXRCE (≤ 5 ms, giám sát trong bay). Mọi kiểu dữ liệu mang thời điểm lấy mẫu, không phải thời điểm nhận.

**Phụ lục ICD — FC → adapter và T1 → T2** (topic chưa có trong `dds_topics.yaml` mặc định thêm theo QĐ-2; kiểm lại danh sách với 1.18):

| Giao diện | Kiểu | Trường chính | Kiểm tra tại biên |
| --- | --- | --- | --- |
| GNSS | `SensorGps` | lat, lon, alt, vel\_n/e/d, vel\_ned\_valid, eph, epv, s\_variance\_m\_s, fix\_type, satellites\_used, jamming\_state, spoofing\_state, `timestamp_sample` (đã bù `SENS_GPS*_DELAY`/PPS; fallback `timestamp`) | M9 (G₁–G₃), M13, ADR-0002 |
| Baro | `VehicleAirData` | baro\_alt\_meter, timestamp\_sample | NaN, bước nhảy |
| Từ kế | `VehicleMagnetometer` | magnetometer\_ga, timestamp\_sample | M\_ok (M9) |
| OF | `VehicleOpticalFlow` | pixel\_flow, delta\_angle, `integration_timespan_us`, quality, distance\_m, min/max\_ground\_distance, `timestamp_sample` | z\_of bù gyro tại adapter (M9) |
| ToF | `DistanceSensor` | current\_distance, signal\_quality, orientation, `timestamp` (không có `timestamp_sample`) | V\_rng (M9) |
| Trạng thái PX4 | `VehicleLandDetected`, `VehicleLocalPosition` (`/fmu/out/vehicle_local_position_v1`, `MESSAGE_VERSION=1`), `TimesyncStatus` (`SOURCE_PROTOCOL_DDS=2`) | landed; xy/z\_reset\_counter, z, timestamp\_sample; estimated\_offset | M10, M13, M14, ADR-0002 |
| T1 → T2: prior | SPSC queue | scan\_id, t\_e, T̄, P₆, chuỗi trạng thái IMU trong cửa sổ scan | T1 lưu (T̄, P₆) theo scan\_id (M6, M8) |
| T1/T2 → T\_log | SPSC ring tĩnh, lock-free | Bản ghi Tầng 1 và dữ liệu thô Tầng 2 (M16) | Đầy ⇒ bỏ, tăng log\_drop\_count; không chặn |
| T\_log → đĩa | MCAP | Boot Header bắt buộc + 3 tầng | Thiếu Boot Header ⇒ log\_analyzer từ chối |
| core → GCS | Gói health 1 Hz | health bitmask, L6, s\_k, log\_drop\_count, cờ sự cố | Đường đi TREO (M16) |

## Công cụ hiệu chỉnh mặt nạ thân

Hình dạng vòng bảo vệ chưa biết, nên mặt nạ được đo trên chính thiết bị. Nguyên lý: điểm từ thân máy **đứng yên trong khung LiDAR** khi môi trường xung quanh chuyển động tương đối.

**Quy trình `odom_tools body_mask_calib`:**

1. Đặt máy trên giá đỡ cao H\_stand > r\_lim, cấm cầm tay, cánh quạt tháo. Chuyển động roll/pitch đạt θ\_exc và yaw đủ 360°, kiểm bằng IMU; thiếu thì công cụ từ chối (M5).
2. Thu N\_w cửa sổ dài W\_c ở nơi có vật thể ở nhiều khoảng cách.
3. Tính h(a), r\_b(a) trên lưới góc 2D; lập ô lõi 𝒞 và ô viền ℬ theo M5.
4. Xuất `body_mask.yaml` kèm báo cáo (số ô, % FOV bị che, hình chiếu) để người duyệt; đối chiếu % FOV với CAD (D-f).
5. Kiểm lại trong bay: đếm điểm sót r ≤ r\_lim sau mặt nạ, có trong `lio_quality`.

**Chứng minh công cụ đúng:**

| Bước | Cách | Đạt khi |
| --- | --- | --- |
| SITL, hình dạng biết trước | Gắn vòng bảo vệ có hình học biết trước vào model gz, chạy công cụ, so mặt nạ với hình thật | IoU và tỉ lệ bỏ nhầm điểm môi trường theo M15 |
| SITL, ca âm | Chạy khi không có vòng bảo vệ | Mặt nạ rỗng |
| SITL, ca khó | Máy đứng yên cạnh tường (môi trường cũng "đứng yên") | Công cụ từ chối, báo "thiếu chuyển động" thay vì che nhầm tường |
| Máy thật | Chạy 2 lần ở 2 nơi khác nhau | Hai mặt nạ khớp và điểm sót trong bay theo M15 (TREO) |

**Cần làm lại khi:** thay vòng bảo vệ, tháo lắp LiDAR, hoặc số điểm sót trong bay vượt ngưỡng (health báo).

## Lỗi thấy trước và cách chặn

Mỗi lỗi dưới đây đã gặp ở dự án trước, trong E1–E28, hoặc là lỗi điển hình của LIO. Cách chặn ưu tiên bằng cấu trúc (không thể viết sai), sau đó mới đến test.

| # | Lỗi | Hậu quả | Chặn bằng cấu trúc | Test bắt |
| --- | --- | --- | --- | --- |
| F1 | Trộn quy ước khung ENU/NED, FLU/FRD | Bay sai hướng, dấu yaw ngược | Một module chuyển đổi duy nhất ở biên; kiểu dữ liệu mang khung (type tag) | Chuyển động biết trước: bay Bắc 10 m ⇒ x\_NED +10 |
| F2 | Sai đơn vị: gia tốc IMU Livox theo g, góc gói theo 0.01°, thời gian theo 0.1 µs | Khử méo và lan truyền sai gấp 9.81 / 1000 lần | Chuyển đơn vị chỉ ở adapter; assert khoảng giá trị | ‖a‖ ∈ \[γ − 1, γ + 1\] m/s² khi đứng yên (M15) |
| F3 | Bù trễ hai lần (`EKF2_EV_DELAY` + timestamp\_sample) | 0.3 m @ 10 m/s, 0.6 m @ 20 m/s | Quy tắc: timestamp\_sample đúng thì EV\_DELAY = 0; kiểm param lúc khởi động | Bay 10 m/s, đo lệch EKF2 − EV theo hướng bay |
| F4 | Chèn bản đồ bằng tư thế chưa được T1 xác nhận | Bản đồ lệch vĩnh viễn | Chỉ chèn sau Ack; NACK thì bỏ | Unit test: NACK ⇒ bản đồ không đổi |
| F5 | Điểm thân máy lọt vào bản đồ | Planner thấy vật cản ảo dính theo xe; khớp sai | Mặt nạ thân bắt buộc; thiếu hoặc sai serial thì health ≠ OK, không arm | Đếm điểm sót r ≤ r\_lim (M5) |
| F6 | Trôi im lặng theo hướng suy biến | Xé bản đồ, va chạm | α theo hướng riêng; σ hướng yếu tăng thật | NEES trục yếu trong biên (S-DEGEN) |
| F7 | Re-entry làm EV nhảy | PX4 từ chối EV rồi tự reset (E28) | Δ hấp thụ vào F; không đường nào khác ghi vào EV | Bước EV giữa hai mẫu < 3σ |
| F8 | Đua dữ liệu T1/T2 | Lỗi ngẫu nhiên, khó tái hiện | Mỗi dữ liệu một luồng ghi; chỉ trao qua SPSC queue | ThreadSanitizer trong CI |
| F9 | T2 vượt chu kỳ (> 100 ms) | Scan chồng, gói cũ | Cổng gói cũ (M8); bỏ scan khi hàng đợi đầy, đếm và báo | p99 T2 ≤ T\_T2 (M15) |
| F10 | Bộ nhớ tăng dần (bản đồ) | Treo máy khi bay lâu | Bể tĩnh, LRU; không cấp phát trong vòng lặp nóng | Bay 40 phút: RAM phẳng |
| F11 | NaN / Inf lan vào bộ lọc | Phân kỳ toàn bộ | Chặn tại biên mọi nguồn; P đối xứng hoá sau mỗi cập nhật | Fuzz đầu vào |
| F12 | Khác phiên bản PX4 / param sai | Lỗi nhảy z, mission bị loại (1.18) | `px4_config` theo phiên bản; odom đọc lại param lúc khởi động, sai thì không arm | Test khởi động với param sai cố ý |
| F13 | Gián đoạn EV do treo hoặc DDS | Reset ngầm, failsafe (E28) | EV xuất từ T1 theo nhịp IMU; watchdog timer riêng (M13) | S14a: EV liên tục dưới tải CPU 100 %; S14b: gián đoạn bằng thời gian đứt |
| F14 | Bias giả do rung alias trên IMU 200 Hz | Trôi yaw, nghiêng | Đo phổ trên máy thật trước khi chọn nguồn IMU (D-c) | FFT IMU ở 3 mức ga |
| F15 | Lỗi trong chính harness test (E-series: luồng EV chết, hai tiến trình chồng, sai tham số mission) | Kết luận sai mà không ai biết | Khoá một tiến trình, kiểm trước khi chạy (§kiểm chứng công cụ) | Ca "phải trượt" cho mỗi test |
| F16 | Ghi log làm nghẽn luồng nóng, đầy ổ, hỏng file khi sập nguồn | EV gián đoạn; mất bằng chứng sự cố | SPSC tĩnh không chặn; T\_log khác nhân, ưu tiên thấp; xoay phân đoạn + fsync; định mức 10 GB bảo vệ gói sự cố (M16) | S24a |

## Kiến trúc dự án và quy trình

Dự án mới từ đầu, tách lõi thuật toán khỏi ROS để test không cần mô phỏng. Repo `uav-odometry` (đã chốt, D-a).

```
uav-odometry/
  livox_driver/  C++17, viết mới trong repo (tham khảo livox_ray_source của CP): SDK2 nhúng (pin 68ae1e1d), giải mã gói,
                 chỉ nhận PTP, theo dõi đứt UDP, health; node phát PointCloud2 + Imu; không include odom_*
  odom_core/     C++17, không ROS: trạng thái + ESIKF (T1), lidar/ (L1–L7), nguồn, phân xử, quản lý khung, health
    include/ src/ test/          gtest; mỗi module có test đơn vị
  odom_ros/      node rclcpp mỏng: nhận PointCloud2/Imu của livox_driver + px4_msgs, xuất EV, arming check, nạp param / mặt nạ
  odom_tools/    body_mask_calib, extrinsic_check, timesync_check, log_analyzer
  odom_sim/      thế giới gz (môi trường ENV-A…H), model Mid-360S + vòng bảo vệ, bộ tiêm lỗi, ghi ground truth, bộ chấm, chạy kịch bản
  px4_config/    1.18/params.yaml + script đọc lại và so param trên FC
  datasets/      chỉ manifest + hash + script tải (không để bag trong git)
  docs/          spec/  icd/  adr/  test_catalog/  results/
  ci/            workflow các mức L0–L3
```

**Driver Livox (chốt 2026-12-05):** viết riêng trong repo, tự duy trì; không theo `livox_ros_driver2`, không dùng CustomMsg, không tách repo (repo mới thay thế collision-prevention, không chạy song song nên không có tranh cổng SDK2).

- **Tham khảo từ CP** (commit 2be2538, `livox_ray_source`): giải mã gói spherical và Cartesian (cao/thấp), quy ước chỉ nhận time\_type PTP, no-return giữ hướng (depth 0), `UdpContinuityTracker`, cờ link ẩn spdlog của SDK2 (`-Wl,--exclude-libs,liblivox_lidar_sdk_static.a`, xuất theo target), cấu hình Mid-360S, test gói thật mẫu.
- **Không mang sang:** cân bằng tia, mặt nạ hình trụ, chia khung theo sector — thuộc logic tránh vật cản.
- **Một đường dữ liệu:** node `livox_driver` → `PointCloud2` + `Imu` → `odom_ros` trong cùng container composable (intra-process, không sao chép); bag phát lại đi đúng đường này. Trễ thêm ≤ 1 ms.
- **Quy tắc CI:** `livox_driver` không include `odom_*`; phụ thuộc một chiều.

**Git:**

- `main` được bảo vệ: không push thẳng; chỉ merge qua PR đã qua kiểm tra CI.
- Nhánh tính năng ngắn (≤ 3 ngày), squash merge, xoá nhánh sau khi merge.
- Tag theo mốc (`m0`, `m1`, …). Mỗi quyết định kiến trúc là một ADR trong `docs/adr/`.
- Không commit bag, log lớn, mặt nạ của máy cụ thể; những thứ đó có manifest và hash.
- Tài liệu quá trình xoá sau mỗi mốc, chỉ giữ kiến trúc và ICD cuối.

**Các mức CI:**

| Mức | Chạy gì | Khi nào | Thời gian mục tiêu |
| --- | --- | --- | --- |
| L0 | Hai bản build riêng: TSan; ASan + UBSan. Unit test, kiểm định dạng ICD | Mọi PR | ≤ 10 phút |
| L1 | Phát lại bag vàng ở chế độ lockstep đơn luồng (T2 trễ giả lập cố định, thời gian theo bag), so với tham chiếu | Mọi PR | ≤ 15 phút |
| L2 | SITL smoke: 3 kịch bản ngắn | Hàng đêm hoặc PR có nhãn | ≤ 45 phút |
| L3 | Toàn bộ ma trận: 22 seed trên core-sim lockstep; 5–10 seed trên SITL gz (chi phí RTF đo ở M0) | Trước khi gắn tag mốc | Theo ma trận |

**Quy trình mỗi gói việc (WP):**

1. Spec + ICD của WP được duyệt.
2. Viết kịch bản test và tiêu chí đạt **trước** khi viết code, kèm ca "phải trượt".
3. Agent triển khai theo prompt chi tiết; kiến trúc sư review.
4. Nộp bằng chứng (kết quả test, log, số đo) vào `docs/results/`.
5. Cổng SE: đạt tiêu chí và không đổi ICD ngoài phạm vi thì merge; đổi ICD thì phải có ADR.

**Trên máy chủ dự án:** một cây làm việc duy nhất cho mỗi repo, không worktree hay bản clone phụ. Build nặng (PX4, gz) chạy ở máy riêng hoặc cloud.

## Kiểm chứng công cụ test

Một công cụ test chỉ được dùng để kết luận khi đã có bằng chứng nó đo đúng. E1–E28 đã gặp 5 lần harness sai (luồng EV chết im lặng, hai tiến trình chạy chồng, PX4 treo, tham số mission sai chuẩn 1.18, ghi đè script) — đó là lý do phần này bắt buộc.

| Công cụ | Bằng chứng đúng | Cách làm | Đạt khi |
| --- | --- | --- | --- |
| Bộ chấm (ATE, RPE, trôi, NEES) | Test vàng: quỹ đạo tổng hợp với lỗi biết trước (lệch 1 m, xoay 2°, trôi 1 %, lệch thời gian 20 ms) | So số bộ chấm báo với số đã tiêm; đối chiếu chéo với công cụ độc lập (evo) | Sai khác ≤ 1 %; khớp evo ≤ 1 mm |
| Ghi ground truth (gz) | Khung và thời gian đúng | Chuyển động biết trước (bay Bắc 10 m, quay phải 90°); so thời điểm GT với cảm biến mô phỏng | Dấu và trục đúng; lệch thời gian ≤ 1 ms |
| Mô phỏng cảm biến | Thống kê khớp cấu hình | Đo từ log: Allan variance IMU; phần dư LiDAR trên mặt phẳng biết trước theo khoảng cách; mô hình lỗi GNSS | Trong ±10 % cấu hình; σ LiDAR tăng theo r đúng mô hình |
| Khử méo của mô phỏng | LiDAR mô phỏng có thời gian theo điểm | Ghép quét con có offset\_time; bay ngang qua tường ở 10 m/s khi tắt khử méo | Tường bị méo đúng lượng v·Δt |
| Bộ tiêm lỗi | Lỗi được tiêm đúng độ lớn và thời điểm | Ghi cả đầu vào và đầu ra của bộ tiêm; kiểm độc lập | Sai ≤ 1 % độ lớn, ≤ 1 chu kỳ thời gian |
| Harness chạy kịch bản | Không nhiễm chéo, cấu hình đúng | Kiểm trước khi chạy: khoá một tiến trình, không còn PX4 cũ, in phiên bản PX4 + commit, đọc lại toàn bộ param, ghi seed; heartbeat của mọi luồng | Mọi kiểm tra qua thì mới chạy; luồng chết thì kết quả bị đánh dấu vô hiệu |
| Mỗi tiêu chí đạt | Test bắt được lỗi thật | **Ca phải trượt:** chạy cùng kịch bản với lỗi cố ý (ví dụ HGT\_REF=EV để lộ lỗi z, tắt mặt nạ thân, bù trễ hai lần) | Tiêu chí báo TRƯỢT; nếu báo ĐẠT thì chính test sai |
| Tính tái lập | Kết quả không phụ thuộc may rủi | Luật không lỗi: n = ⌈ln β / ln(1 − p)⌉ (p = 10 %, β = 0.1 ⇒ 22) trên core-sim lockstep; SITL gz 5–10 seed để đối chiếu | 0 lỗi trên n lần; 5 seed chỉ cho max, không ước được p95 |
| Dữ liệu bay đánh giá | RTK làm ground truth, sai số biết | Ghi RTK (chỉ làm GT, không vào bộ lọc); kiểm sai số RTK bằng điểm đứng yên ≥ 5 phút; đối chiếu thêm sai khép vòng và độ nhất quán bản đồ. | Mỗi chỉ số ghi kèm sai số của chính phương pháp đo |

**Quy tắc:** một kết quả test chỉ có hiệu lực khi kèm (1) phiên bản công cụ đã qua test vàng, (2) báo cáo kiểm trước khi chạy, (3) kết quả ca phải trượt.

**Bổ sung:**

| Công cụ | Bằng chứng đúng | Cách làm | Đạt khi |
| --- | --- | --- | --- |
| `extrinsic_check` | Ngoại tham đúng | Chuyển động biết trước quanh từng trục; so quỹ đạo LiDAR / IMU / GNSS; ca phải trượt: tiêm lệch ngoại tham biết trước | Bắt được lệch tiêm; sai theo M15 (TREO) |
| `timesync_check` | Đo lệch thời gian đúng | Tiêm lệch PTP và θ̂ biết trước trong SITL; so τ̂\_LI, θ̂ ước lượng | Sai ≤ 10 % lệch tiêm |
| Tách dữ liệu | Không overfit ngưỡng | Bộ chỉnh và bộ đánh giá (held-out) tách theo chuyến bay và môi trường, ghi manifest | Ngưỡng TREO chỉ chốt trên bộ chỉnh |
| log\_analyzer + T\_log | Kích hoạt và tái hiện đúng | Test vàng: tạo lỗi nhân tạo, kiểm Tầng 2 đổ đúng \[−20 s, +10 s\], tái hiện L1 ra đúng quỹ đạo; ca phải trượt: Boot Header hỏng hoặc thiếu trường bắt buộc | Cửa sổ đúng; khớp bit-for-bit cùng binary; ca phải trượt bị từ chối, báo lỗi rõ |

## Kịch bản test

Tám môi trường lấy từ envelope của dự án; mỗi kịch bản ghép một môi trường với một lỗi hoặc điều kiện thực tế có thể xảy ra ở đó. Ca không xuất hiện trong thực tế đã bị loại (`REVIEW_test_matrix_realism_20261205.md`).

### Môi trường

| Mã | Môi trường | Đặc điểm với LiDAR | Đặc điểm với cảm biến khác |
| --- | --- | --- | --- |
| ENV-A | Tuyến cột điện qua đồng trống | Cột thưa, dây mảnh; suy biến x, y, yaw giữa hai cột | Nhiễu từ gần dây cao thế; GNSS tốt |
| ENV-B | Đô thị cao tầng | Giàu mặt phẳng; vật động (xe, người) | GNSS multipath / NLOS, nhảy |
| ENV-C | Bãi trống, ruộng | Rất ít vật thể; chỉ vài bề mặt xa | GNSS tốt; OF chỉ dùng được khi thấp |
| ENV-D | Mặt nước, sông | Nước hầu như không phản xạ; bờ xa | OF hỏng trên nước chảy |
| ENV-E | Bìa rừng, cây | Tán lá lay theo gió (vật động chậm) | GNSS suy giảm dưới tán |
| ENV-F | Công trình công nghiệp lặp (bồn, giàn) | Cấu trúc lặp → khớp nhầm | Nhiễu từ kim loại |
| ENV-G | Leo / hạ sát mặt tiền nhà cao | Vật thể từ gần sang xa rồi mất; re-entry khi hạ | Baro bị áp gió mặt tường |
| ENV-H | Bãi cất / hạ cánh khác độ cao | Gần đất, nhiều điểm thân máy và mặt đất | Áp cánh quạt lên baro; ToF |

### Kịch bản

| Mã | Môi trường | Điều kiện / lỗi | Tốc độ | Đạt khi | Mốc |
| --- | --- | --- | --- | --- | --- |
| S01 | B | Danh định, GNSS tốt | 5 / 10 / 20 m/s | Trôi LIO, NEES trong biên; EV bám PX4 ≤ ngân sách | M1 |
| S02 | A | Suy biến giữa hai cột | 5 / 10 m/s | Hướng yếu được nhận ra (ρ < 1), σ tăng, GNSS dẫn; không trôi im lặng | M3 |
| S03 | A | Nhiễu từ gần dây khi khởi tạo và khoá ENU | 5 m/s | Mag bị cô lập; khoá ENU theo Doppler đúng | M3 |
| S04 | C | Gần như mù, chỉ bề mặt xa 60–100 m | 10 m/s | Điểm xa được dùng với σ đúng; BLIND → GOOD không nhảy EV | M4 |
| S05 | D | Bay dọc sông, bờ xa | 5 / 10 m/s | Không nhận nước thành mặt phẳng sai; OF bị loại khi nước chảy | M3 |
| S06 | E | Tán lá lay, GNSS suy giảm | 3 / 5 m/s | Trôi trong ngân sách định vị; ray-cast chỉ bật nếu vượt (M11) | M3 |
| S07 | F | Cấu trúc lặp | 5 m/s | Không khớp nhầm sang chu kỳ bên cạnh (inlier, NIS bắt được) | M3 |
| S08 | G | Leo lên vùng mù rồi hạ, nhiều lần/chuyến: leo ngắn (mù 2–4 s) và leo dài (mù > 10 s) để thử cả hai nhánh | 3 m/s dọc | EV liên tục mọi lần chuyển; giữ / xoá bản đồ đúng cổng; không reset ngầm | M4 |
| S09 | B | GNSS nhảy 2 / 5 / 10 m, NLOS tăng chậm, mất 60 s rồi có lại | 5 / 10 m/s | Theo DR H6 / T-I5; F không đổi khi GNSS lỗi | M3 |
| S10 | B | Khoá ENU danh định (lệch 10°) và mag xấu (20°) | 5 m/s | Khoá ENU theo M10 (Δv ≤ Δv\_max); không failsafe | M2 |
| S11 | B, C | Gió 8–12 m/s + giật | 5 / 10 m/s | Lệch bám trong ngân sách sau tune | HIL, bay thật |
| S12 | H | Cất / hạ cánh khác độ cao; áp cánh quạt | — | Land/RTL giảm tốc theo AGL ToF; điểm thân không vào bản đồ | M2–M3 |
| S13 | B | Rung IMU (tần số cánh, gập về DC) | 5 / 10 m/s | Không bias giả; khử méo đúng | M3, bay thật |
| S14 | B | S14a: CPU Orin 100 % + DDS FC → Orin chập chờn 0.2–1 s; S14b: DDS Orin → FC đứt 0.2–1 s | 10 m/s | S14a: EV liên tục, T2 bỏ scan có báo, không phân kỳ; S14b: EV gián đoạn bằng thời gian đứt, PX4 xử lý theo E28 | M5, HIL |
| S15 | B | Nhảy timesync 10 ms; thời gian LiDAR sai offset | 10 m/s | Phát hiện và báo health; không trôi im lặng | M5 |
| S16 | bất kỳ | Máy tính đồng hành chết (cắt EV) ở 5 m và 50 m | đang bay | PX4 Descend theo baro, chấp nhận trôi ngang (QĐ-18: chỉ kiểm hành vi PX4, không thiết kế) | M5 |
| S17 | bất kỳ | Đổi chế độ (RC sang Position, External → Hold) đúng lúc reset hoặc re-entry | 5 m/s | Không giật; counter, home đúng | M2, M5 |
| S18 | B | Chuyến dài 30–40 phút | 5–10 m/s | RAM phẳng; bù z đúng; không reset ngoài kế hoạch | Bay thật |

**Kịch bản bổ sung (review 2026-12-05):**

| Mã | Môi trường | Điều kiện / lỗi | Tốc độ | Đạt khi | Mốc |
| --- | --- | --- | --- | --- | --- |
| S19 | B, E | Mưa / bụi / kính bẩn | 5 m/s | Tag 𝒢 loại đúng; trôi trong ngân sách | M3 |
| S20 | B | Cơ động gắt, bão hoà IMU (O6) | 10–20 m/s | Không bias giả; lan truyền ổn định | M3 |
| S21 | bất kỳ | (a) Mất GNSS + LiDAR, còn OF; (b) mất cả GNSS + LiDAR + OF | 5 m/s | (a) EV liên tục, σ phồng thật; (b) FAIL sau T_fresh + T_deb kể từ phép đo cuối, ngừng EV, sự kiện ghi đủ, PX4 failsafe; chuỗi phép đo dài T_deb ⇒ EV phát lại, FAIL_CLEARED (M13) | M4 |
| S22 | B | Đứt UDP Livox (mất gói, mất hẳn) | 10 m/s | Cờ đứt UDP, scan được đánh dấu; T1 tiếp tục; không reset ngầm | M4 |
| S23 | A, B | Từ kế bị cô lập từ đầu (WMM), \|Δψ\| > 20° khi khoá ENU | 5 m/s | F′ chỉ áp khi Δv ≤ Δv\_max (M10) | M2 |
| S24a | bất kỳ | CPU 100 % + bóp băng thông / đầy định mức đĩa + kill -9 tiến trình ghi log hoặc phụ trợ (không phải bộ ước lượng) | đang bay (HIL) | EV không gián đoạn; trễ T1/T2 trong ngân sách; log_drop_count đúng; file trước mốc sập mở được; gói Tầng 2 chạy lại T1 trên L1 khớp bit-for-bit (cùng binary, cùng kiến trúc) | M5, HIL |
| S24b | bất kỳ | kill -9 tiến trình bộ ước lượng | đang bay (HIL) | EV ngừng; PX4 xử lý như S16; file MCAP đã đóng trước mốc sập mở được | M5, HIL |

Mỗi kịch bản chạy theo luật số lần chạy (22 seed core-sim lockstep, 5–10 seed SITL gz) và có ca phải trượt tương ứng (§kiểm chứng công cụ). ENV-A…H được dựng thành thế giới gz trong `odom_sim`; dữ liệu thật ghi theo cùng mã môi trường.

## Cổng bắt đầu viết code

Code được mở theo hai bậc. Bậc 1 chỉ gồm công cụ test và hạ tầng (M0). Bậc 2 là lõi LIO, chỉ mở khi công cụ đã được chứng minh đúng — nếu không, lõi sẽ được đánh giá bằng công cụ chưa tin được.

**Bậc 1 — mở code công cụ và hạ tầng khi:**

- [ ] Chủ dự án duyệt kiến trúc LIO (8 khối, hai luồng) và ICD
- [ ] Chủ dự án duyệt cấu trúc repo, quy tắc git, các mức CI và quy trình WP
- [ ] Chủ dự án duyệt danh sách lỗi thấy trước F1–F16
- [ ] Chủ dự án duyệt ma trận kịch bản S01–S24
- [ ] Chủ dự án duyệt kiến trúc toán học M1–M16 (gồm sổ ngưỡng M15)
- [ ] Chủ dự án duyệt phụ lục ICD (FC → adapter, T1 → T2) và bảng phạm vi M0–M5

**Bậc 2 — mở code lõi LIO khi:**

- [ ] Bộ chấm qua test vàng và khớp evo
- [ ] Ghi ground truth đúng khung và thời gian
- [ ] Thống kê cảm biến mô phỏng khớp cấu hình; LiDAR mô phỏng có thời gian theo điểm
- [ ] Bộ tiêm lỗi và harness qua kiểm tra (khoá tiến trình, đọc lại param, heartbeat luồng)
- [ ] Công cụ mặt nạ thân qua ca SITL có hình dạng biết trước (IoU ≥ 0.95)
- [ ] Thế giới ENV-A…H dựng xong trong gz

**Thứ tự kiểm bắt buộc:** SITL gz → dataset → bay thật. Không bước nào được bỏ qua; dataset chỉ bắt đầu khi SITL đạt, bay thật chỉ khi cả hai đạt.

**Bậc 3 — mở bay thật khi:**

- [ ] Toàn bộ kịch bản của mốc đạt theo luật số lần chạy, kèm ca phải trượt; S18 đã chạy 40 phút dạng replay / SITL tăng tốc
- [ ] Dataset (bag thật cùng mã môi trường) đạt cùng tiêu chí trên bộ held-out (không dùng để chỉnh ngưỡng), so với GT của dataset
- [ ] Driver Livox qua test gói thật mẫu; PTP ≤ 0.1 ms đo trên máy thật
- [ ] Chuyến đánh giá có RTK ghi GT; sai số RTK kiểm bằng điểm đứng yên ≥ 5 phút trước chuyến

### Phạm vi mốc M0–M5

| Mốc | Phạm vi | Kịch bản chính | Điều kiện ra |
| --- | --- | --- | --- |
| M0 | Hạ tầng, driver, công cụ test, core-sim lockstep, thế giới gz | — | Bậc 2 đạt; đo RTF gz; kiểm OctVox tách được |
| M1 | Lõi LIO trên dataset + SITL | S01 | NEES trong biên; đo T22, N\_it, T\_T2 |
| M2 | Giao diện PX4: sự kiện khung, khoá ENU, cất/hạ | S10, S12, S17, S23 | X1, T-I2, H-MIS đạt |
| M3 | Đa nguồn và lỗi nguồn | S02, S03, S05, S06, S07, S09, S13, S19, S20 | Trôi trong ngân sách; GNSS theo T-I5 |
| M4 | Mất / có lại LiDAR | S04, S08, S21, S22 | Cổng M12 đúng cả hai nhánh |
| M5 | Bền vững hệ thống | S14a/b, S15, S16, S18, S24a/b | Không phân kỳ; S18 replay 40 phút |

S11 (gió) chạy ở HIL và bay thật sau Bậc 3.

### Quyết định (đã chốt 2026-12-05)

| # | Câu hỏi | Đề xuất | Ảnh hưởng nếu chọn khác |
| --- | --- | --- | --- |
| D-a | Tên và vị trí repo mới | Repo riêng `uav-odometry`, một cây làm việc trên máy; driver Livox là package trong repo (đã chốt) | Trong uav-navigation: chung CI, dễ đụng mã cũ |
| D-b | Nền LIO | Chỉ kế thừa cấu trúc OctVox/HKNN của Super-LIO; bộ giải tự viết (hai tầng T2/T1). M0 kiểm OctVox tách được không ROS: được thì bọc, không viết lại | Fork trực tiếp: nhanh hơn nhưng kéo theo cấu trúc ROS vào lõi |
| D-c | Nguồn IMU (D5) | IMU Mid-360S; dự phòng theo thứ tự: giảm chấn cụm LiDAR → IMU ngoài đồng bộ phần cứng → IMU FC kèm trạng thái t\_d | IMU FC: lệch 5 ms ở 5 rad/s, 40 m ⇒ sai khử méo \~1 m; giảm chấn: thêm khối lượng, sửa CAD, ảnh hưởng ổn định ngoại tham |
| D-d | Dạng sai số bộ lọc (D2) | ESIKF; NEES không đạt thì thử FEJ hoặc chỉnh Q trước, Right-InEKF sau cùng | — |
| D-e | Ground truth khi bay đánh giá | Một máy thu RTK: luồng tới FC là nghiệm thường, tắt hoàn toàn RTCM và kiểm băng thông; log dữ liệu thô → PPK với trạm base làm GT; chỉ dùng đoạn Fix, đoạn Float/Single thay bằng sai khép vòng và nhất quán bản đồ. Bay thường không RTK | Đưa RTK vào bộ lọc khi đánh giá: kết quả không còn đại diện cho bay thường |
| D-f | Thời điểm có vòng bảo vệ thật | Chốt cơ khí (vị trí LiDAR + vòng bảo vệ) trước M2; CAD tính % FOV bị vòng bảo vệ và cánh quạt che (kể cả cánh uốn khi nâng tải) | Trễ thì M2 chỉ có bằng chứng SITL |

**Nguồn:** `SPEC_odometry_rev7.4_SA_20261203.md`, `ARCH_target_odometry_v1_20261201.md`, `ANALYSIS_lio_technique_and_lidar_gap_continuity_20261201.md`, `ASSESS_lio_core_status_and_program_20261205.md`, `REVIEW_test_matrix_realism_20261205.md`, [thông số Mid-360S](https://www.livoxtech.com/mid-360s/specs).
