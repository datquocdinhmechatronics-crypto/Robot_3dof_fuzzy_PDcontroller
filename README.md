# Cánh tay Robot 3-DOF — Mô hình hóa & Điều khiển Fuzzy PD

Mô phỏng đầy đủ một cánh tay robot 3 bậc tự do (3-DOF, phẳng): từ mô hình động học/động lực học Euler-Lagrange, động học nghịch bằng phương pháp Jacobian chuyển vị, đến bộ điều khiển PD mờ (Fuzzy PD) bám quỹ đạo — hiện thực trên MATLAB/Simulink (Stateflow) theo kiến trúc vòng kín.

![Kiến trúc hệ thống](images/architecture.svg)

## Tính năng chính

- **Động lực học đầy đủ**: phương trình Euler-Lagrange với ma trận quán tính M(θ), ma trận Coriolis C(θ,θ̇) (qua hệ số Christoffel), vector trọng trường G(θ), ma sát nhớt + Coulomb.
- **Động học nghịch (IK)**: phương pháp Jacobian chuyển vị (Jacobian Transpose, η = 0.5) — không cần nghịch đảo ma trận, ổn định số tốt gần điểm kỳ dị.
- **Bộ điều khiển Fuzzy PD**: logic mờ Mamdani 7 mức ngôn ngữ (NB…PB), bảng luật 7×7 dạng Macvicar-Whelan, giải mờ theo trung bình trọng số — hiện thực trực tiếp dưới dạng MATLAB Function (Stateflow), không phụ thuộc Fuzzy Logic Toolbox.
- **2 chế độ tín hiệu đặt (Setpoint)**, chuyển đổi bằng cách nối lại 1 đường dây trong Simulink:
  - **Không gian khớp (đang bật)**: mỗi khớp nhận trực tiếp `q_ref(i) = q0(i) + A·sin(2π·f·t)` — cùng pha với điều kiện đầu của robot nên không lệch tại t = 0, phù hợp để kiểm tra khả năng bám của Fuzzy PD.
  - **Không gian Descartes**: quỹ đạo hình thang (tăng/đều/giảm tốc) hoặc hình sin theo (X, Y), qua khối `Trajectory` → `IK_Function`.

## Cấu trúc repository

```
.
├── models/
│   └── robot_dynamics.slx       # Mô hình Simulink chính (Stateflow charts nhúng sẵn)
├── src/
│   ├── init_robot.m             # Thông số robot DUY NHẤT (m, L, g, b, q0, Ge/Gde/Gu...)
│   └── pid_canhtay.m            # Script chạy mô phỏng (entry point)
├── controllers/
│   └── fuzzy_pd_control.m       # Bản tham chiếu của logic Fuzzy PD (đã nhúng sẵn trong .slx)
├── docs/
│   └── Bao_cao_*.docx           # Báo cáo đầy đủ: mô hình hóa, thiết kế, phân tích, kinh nghiệm
└── images/
    └── architecture.svg
```

## Yêu cầu môi trường

- MATLAB R2016a hoặc mới hơn
- **Simulink** + **Stateflow** (bắt buộc — cả Dynamics, IK, Trajectory và Controller đều là MATLAB Function/Stateflow chart)
- Không cần Fuzzy Logic Toolbox (logic mờ tự hiện thực bằng code thuần)

## Cách chạy

```matlab
cd src
pid_canhtay   % tự gọi init_robot, sau đó sim('robot_dynamics', 20)
```

Sau khi chạy, mở Scope trong mô hình để xem góc khớp thực tế (`q`) bám theo tín hiệu đặt (`q_ref`) ra sao qua từng khớp.

Muốn đổi biên độ/tần số dao động: sửa 2 khối Gain (`Bien do A`, `omega (2*pi*f)`) bên trong subsystem `Setpoint Sin (Khong gian khop)`.

## Tóm tắt kỹ thuật

| Thành phần | Phương pháp |
|---|---|
| Động học thuận | Tích các ma trận chuyển vị DH (3 khâu phẳng) |
| Động lực học | Euler-Lagrange — M(θ)θ̈ + C(θ,θ̇)θ̇ + G(θ) + τf = τ |
| Động học nghịch | Jacobian Transpose, qₖ₊₁ = qₖ + η·Jᵗ·(Xref − X(qₖ)), η = 0.5 |
| Bộ điều khiển | Fuzzy PD — Mamdani, 7×7 rule base, giải mờ trung bình trọng số |
| Quy ước sai số | e = q_thực − q_đặt *(ngược PID kinh điển — bắt buộc để đúng dấu bảng luật)* |

Chi tiết đầy đủ (suy diễn công thức, hàm thuộc, bảng luật, phân tích kết quả) xem trong `docs/`.

## Hạn chế đã biết

- Fuzzy PD **không có khâu tích phân** → có thể tồn tại sai số tĩnh nhỏ dưới tác động trọng lực (đặc biệt khớp 1).
- Khối lượng `m1, m2, m3` và chiều dài `L1, L2, L3` hiện đang hard-code trực tiếp trong các Stateflow chart (đồng bộ thủ công với `init_robot.m`), chưa liên kết Parameter tới workspace.
- Hệ số học η = 0.5 của IK đã kiểm chứng ổn định với hình học hiện tại; đổi đáng kể chiều dài khâu nên kiểm tra lại độ hội tụ.

## License

Phát hành theo giấy phép MIT — xem [LICENSE](LICENSE).

## Tác giả

**Đinh Quốc Đạt** — Kỹ thuật Cơ điện tử, HCMUTE
📧 datquocdinh.mechatronics@gmail.com · [LinkedIn](https://linkedin.com/in/dinh-quoc-dat-056329415)
