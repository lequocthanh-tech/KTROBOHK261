# Web 3D Digital Twin — Hệ Thống Mô Phỏng Dây Chuyền Sản Xuất & Đóng Gói Đa Robot (`KTROBOHK261`)

Mô hình **Digital Twin 3D thời gian thực (60 FPS)** trên nền tảng web mô phỏng toàn bộ dây chuyền sản xuất, kiểm tra thị giác máy và đóng gói tự động tích hợp **3 robot công nghiệp** phối hợp đồng thời:

1. **Robot Song Song Delta 4-DOF (`FANUC M-1iA/0.5S`)** — Gắp thanh kẹo tốc độ cao trên băng tải chuyển động dựa theo **iRVision + Line Tracking (`LNTK[1]`)**, nắn thẳng góc Yaw và xếp cụm 4 thanh.
2. **Robot Tay Máy 6 Bậc Tự Do (`Yaskawa Motoman GP12` — Cổ tay cầu Spherical Wrist)** — Gắp cụm 4 thanh kẹo xếp thành 2 lớp vào thùng carton trên Băng tải 3.
3. **Robot Bốc Xếp Tải Trọng Nặng 6-DOF (`KUKA KR210 R2700-2`)** — Đón thùng carton đã niêm phong/quét mã vạch ở cuối chuyền và xếp lên pallet trên xe tự hành AGV/AMR.

Dự án được xây dựng thuần bằng **HTML5, CSS3 (Industrial Dark SCADA)** và **JavaScript ES6 Modules + Three.js**, chạy trực tiếp trên trình duyệt web thông qua máy chủ HTTP tĩnh mà không yêu cầu bước cài đặt hay biên dịch phức tạp.

---

## 🎥 Video Thuyết Trình & Demo Hệ Thống

[![YouTube Demo](https://img.shields.io/badge/YouTube-Xem_Video_Thuyết_Trình-FF0000?style=for-the-badge&logo=youtube&logoColor=white)](https://youtu.be/jOkTyA5pfTA)

[![Video Thuyết Trình Hệ Thống Digital Twin](https://img.youtube.com/vi/jOkTyA5pfTA/hqdefault.jpg)](https://youtu.be/jOkTyA5pfTA)

> 👆 *Nhấn vào nút hoặc hình phía trên để mở trực tiếp video thuyết trình trên YouTube: [https://youtu.be/jOkTyA5pfTA](https://youtu.be/jOkTyA5pfTA)*

---

## 🌟 Các Phân Hệ & Tính Năng Kỹ Thuật Chính

### 1. Mô Hình Động Học (FK / IK) & Nội Suy Quỹ Đạo
* **Động học song song Delta 3-DOF / 4-DOF** (`Delta3DOFKinematics`, `Delta4DOFKinematics`): giải bài toán động học ngược hình học (Sphere-Plane / Trilateration) kèm điều khiển trục xoay thứ 4 (`Yaw / θ4`) và kiểm tra giới hạn không gian làm việc (`R_max = 250 mm`, `Z ∈ [-445, -340] mm`).
* **Động học tay máy 6 bậc** (`Yaskawa6DOFKinematics`, `HeavyPalletizerRobot`): biểu diễn hệ trục Denavit-Hartenberg (DH Frames `{0}..{6}`), giải tách cổ tay cầu (`Spherical Wrist`), quy đổi xung Encoder chuẩn `Yaskawa Pulse Ratio`.
* **Nội suy đa thức bậc 5 & Vẽ quỹ đạo 3D** (`TrajectoryPlanner`, `TrajectoryTrail`): lập lịch chuyển động mượt `MOVJ` (không gian khớp) và `MOVL` (đường thẳng Cartesian), kèm **Đồ thị động học kiểu MATLAB** (`MatlabKinematicsPlotter`) phân tích trực tiếp góc khớp `θ`, vận tốc góc `ω` và gia tốc góc `α`.

### 2. Ba Tay Cầm Lập Trình Công Nghiệp (Teach Pendant) Thực Thi Trực Tiếp
Mỗi robot đều có tay cầm điều khiển riêng (hỗ trợ chế độ **Dock phải** hoặc **Cửa sổ nổi Float**, Jog theo `BASE / JOINT / WORLD / TOOL / USER`, lưu trữ biến vào trình duyệt `localStorage`):

* **Delta 4-DOF Teach Pendant (`FANUC R-30iB TP`):**
  * Soạn thảo & thực thi trực tiếp mã lệnh chuẩn **FANUC TP** (`J`, `L`, `VISION RUN_FIND`, `VISION GET_OFFSET ... VR[1]`, `TRACKING START/END LNTK[1]`, `VOFFSET,VR[1]`, `Offset,PR[R[1]]`, `RO[1]=ON/OFF`, `WAIT`, `LBL/JMP`, `R[n]`, `IF ...`, `END`).
  * Thanh **Live Telemetry iRVision & Line Tracking** hiển thị theo thời gian thực giá trị thanh ghi Vision `VR[1] (X, Z, θ)`, hàng đợi `FIFO OK`, đếm lỗi `NG`, xung `Encoder Pulse`, độ lệch `ΔP` và công thức bám động `X(t) = X0 − ΔP × 0.1 mm`.
  * Quản lý danh sách **Position Registers `P[1..N]`** (thêm, xóa, đổi tên, sắp xếp, bắt tọa độ 3D tức thời hoặc nhập tay, chèn trực tiếp lệnh `J/L P[n]` vào chương trình) và đánh dấu dòng code đang chạy khi bật `AUTO DEMO`.
* **Arm 6-DOF Teach Pendant (`Yaskawa YRC1000 — INFORM III`):**
  * Chỉnh sửa & chạy từng dòng hoặc cả Job theo cú pháp **INFORM III** (`MOVJ`, `MOVL`, `DOUT`, `TIMER`, `WAIT`, `JUMP/CALL`), tích hợp chế độ sửa code tự do nhiều dòng.
  * Quản lý đa biến vị trí **`P000..P0xx`** (chọn, thêm/xóa/đổi tên/bắt tọa độ 3D/nhập tọa độ số/kiểm tra tầm với IK/chèn lệnh `MOVJ/MOVL`) và hiển thị dòng chạy thực tế trong chế độ Auto.
* **Heavy Palletizer 6-DOF Teach Pendant (`KUKA KR210`):**
  * Lập trình quy trình bốc xếp thùng lên pallet, quản lý biến vị trí `P000..P0xx`, Jog đa hệ tọa độ và theo dõi dòng chạy trực tiếp theo trạng thái Auto của robot.

### 3. Thị Giác Máy & Bám Băng Tải Động (Vision + Encoder Line Tracking)
* **Camera Cognex In-Sight** (`MachineVisionController`) đặt tại mặt phẳng quét `X = 2.80 m` trên Băng tải 1, kiểm tra kích thước/tọa độ tâm `(X0, Z0)` và góc xoay `θ` của từng thanh kẹo, có cửa sổ **Vision PIP** quan sát trực tiếp.
* **Hàng đợi FIFO & Loại phế phẩm (`VacuumAndSensorEngine`):** Các thanh kẹo đạt chuẩn (`OK`) được chốt mốc `baseEncoderPulse` và đưa vào `visionQueue`; thanh lỗi (`NG`) không vào hàng đợi và bị xilanh khí nén `DO_REJECT` đẩy vào thùng phế phẩm tại `X = 2.45 m`.
* **Bám đuổi tốc độ cao:** Bộ điều khiển dùng xung Rotary Encoder (`0.1 mm/pulse`) cập nhật vị trí kẹo `X(t) = X0 − ΔPulse × 0.1 mm` từng khung hình, giúp đầu hút Delta hạ sát gắp chính xác thanh kẹo đang chạy, sau đó trả góc `Yaw → 0°` và thả lần lượt vào 4 khe cụm trên Băng tải 2.

### 4. An Toàn Công Nghiệp, Dây Chuyền Toàn Diện & Hệ Thống SCADA
* **Bảo vệ va chạm & Kỳ dị động học:** `IndustrialCollisionEngine` (hai chế độ `FSU Guard` và `Shock Lock`, hiển thị vùng an toàn 3D) và `SingularityEngine` (giám sát định thức Jacobian `det(J) = 0`, cảnh báo biên kỳ dị khớp).
* **Dây chuyền khép kín:** Tạo hình & bọc kẹo Flow-Wrap (`CandyProductionLine`), máy dựng thùng carton (`CaseErectorStation`), 3 băng tải phối hợp, máy dán băng keo tự động (`Carton Sealer`), đầu in phun ngày SX/LOT & đầu đọc Barcode, cửa bảo trì tích hợp khóa liên động an toàn (`Safety Gate Interlock`), tháp đèn Andon và tủ điện PLC Yaskawa MP3300 / YRC1000 / biến tần J1000 (`FactoryEnvironment`).
* **Trạm Kỹ Thuật & Giám Sát:** `MPE720 Studio` (Ladder Logic & I/O), `C# / Qt PC Studio` (mô phỏng kết nối UDP Port `10040`), `VIPA HMI SCADA`, dao động ký `Telemetry & Graphs`, tính chỉ số hiệu suất thiết bị **OEE** (`OEECalculator`), `Fault Injection Chaos Lab` (`FaultInjectionPanel`) và động cơ âm thanh công nghiệp Web Audio (`IndustrialSoundEngine`).

---

## 📁 Cấu Trúc Thư Mục Dự Án

```text
KTROBOHK261/
├── index.html                                 # Giao diện chính: 3D Viewport, SCADA Dock & Teach Pendants
├── CHAY_HE_THONG.bat                          # Script 1-click mở server HTTP cổng 8080 trên Windows
├── favicon.ico / favicon.svg                  # Biểu tượng ứng dụng trên tab trình duyệt
├── README.md                                  # Tài liệu giới thiệu & hướng dẫn chạy dự án
├── css/
│   └── style.css                              # Giao diện Industrial Dark SCADA, Teach Pendants & Responsive UI
├── assets/
│   ├── env/
│   │   └── factory_warehouse_1k.hdr           # Bản đồ ánh sáng môi trường IBL/PBR nhà xưởng
│   └── models/                                # 64 mô hình 3D định dạng .glb tối ưu hiệu năng web
└── js/
    ├── main.js                                # Điều phối chính: Scene 3D, Render Loop, Camera & Chu trình Auto
    ├── analytics/
    │   └── OEECalculator.js                   # Tính toán hiệu suất OEE (Availability, Performance, Quality)
    ├── audio/
    │   └── IndustrialSoundEngine.js           # Tổng hợp âm thanh băng tải, giác hút, còi báo động công nghiệp
    ├── hardware/
    │   ├── MP3300HardwareBus.js               # Mô phỏng PLC Yaskawa MP3300 & quét bus I/O 50 Hz
    │   └── YRC1000EthernetServer.js           # Mô phỏng server Ethernet tốc độ cao (Port 10040)
    ├── hmi-scada/
    │   ├── FaultInjectionPanel.js             # Giả lập sự cố (E-Stop, kẹt cửa an toàn, lỗi Barcode...)
    │   ├── TelemetryAndGraphs.js              # Dao động ký Telemetry góc khớp & thông số vận hành
    │   └── VIPAHMIScreen.js                   # Màn hình HMI công nghiệp VIPA giám sát toàn dây chuyền
    ├── kinematics/
    │   ├── CoordinateFrameEngine.js           # Chuyển đổi đa hệ tọa độ BASE/JOINT/WORLD/TOOL/USER & Gizmo 3D
    │   ├── Delta3DOFKinematics.js             # Động học Delta 3-DOF dùng cho Jog & kiểm tra không gian làm việc
    │   ├── Delta4DOFKinematics.js             # Động học Delta 4-DOF (X, Y, Z, Yaw) phục vụ bám băng tải động
    │   ├── MatlabKinematicsPlotter.js         # Vẽ đồ thị góc, vận tốc & gia tốc khớp kiểu MATLAB
    │   ├── SingularityEngine.js               # Phân tích kỳ dị Jacobian det(J) = 0 cho cả 3 robot
    │   ├── TrajectoryPlanner.js               # Nội suy đa thức bậc 5 MOVJ / MOVL
    │   ├── TrajectoryTrail.js                 # Hiển thị đường quỹ đạo TCP trong không gian 3D
    │   └── Yaskawa6DOFKinematics.js           # Động học thuận/nghịch DH & Pulse Ratio cho Arm 6-DOF
    ├── logistics/
    │   └── AGVController.js                   # Điều phối xe tự hành AGV/AMR vận chuyển pallet vào kho
    ├── physics/
    │   ├── IndustrialCollisionEngine.js       # Phát hiện va chạm & khóa an toàn FSU / Shock Lock
    │   └── VacuumAndSensorEngine.js           # Quét laser Cognex, hàng đợi FIFO, cảm biến quang & giác hút
    ├── robots/
    │   ├── ArticulatedArm6DOF.js              # Mô hình 3D & khớp nối Robot Arm 6-DOF Yaskawa GP12
    │   ├── DeltaRobot3D.js                    # Mô hình 3D & cơ cấu tay song song Delta FANUC M-1iA/0.5S
    │   └── HeavyPalletizerRobot.js            # Mô hình 3D & chu trình xếp pallet Robot KUKA KR210
    ├── scene/
    │   ├── CandyProductionLine.js             # Dây chuyền tạo hình, bọc màng Flow-Wrap & cắt thanh kẹo
    │   ├── CaseErectorStation.js              # Trạm máy dựng và gấp đáy thùng carton tự động
    │   ├── FactoryEnvironment.js              # Băng tải 1-2-3, Encoder, Reject Pusher, Sealer, Tủ điện, AGV
    │   └── FactoryHallBuilder.js              # Không gian nhà xưởng công nghiệp & thiết bị phụ trợ
    ├── utils/
    │   └── SceneOptimizer.js                  # Tối ưu hóa Draw Calls & bộ nhớ đồ họa WebGL
    ├── vision/
    │   └── MachineVisionController.js         # Thị giác máy Cognex In-Sight & cửa sổ quan sát PIP
    └── workstations/
        ├── CSharpPCStudioStation.js           # Trạm mô phỏng điều khiển qua PC C# / UDP
        ├── DeltaTeachPendantStation.js        # Tay cầm FANUC TP (iRVision + Line Tracking) cho Robot Delta
        ├── JobLetterT.js                      # Chương trình mẫu quỹ đạo đặc biệt trên Arm 6-DOF
        ├── MPE720StudioStation.js             # Trạm lập trình PLC Ladder & thanh ghi MP3300
        ├── PalletizerTeachPendantStation.js   # Tay cầm lập trình & biến vị trí cho Heavy Palletizer 6-DOF
        └── TeachPendantStation.js             # Tay cầm Yaskawa INFORM III cho Robot Arm 6-DOF
```

---

## 🚀 Hướng Dẫn Khởi Chạy Hệ Thống

> ⚠️ **Lưu ý quan trọng:** Do mã nguồn sử dụng **JavaScript ES Modules** (`import` / `export`) và nạp mô hình `.glb`/`.hdr` qua `fetch`, vui lòng **không mở trực tiếp** file `index.html` bằng giao thức `file://` (trình duyệt sẽ chặn CORS). Hãy khởi chạy qua một trong các cách sau:

### Cách 1: Chạy nhanh 1-click trên Windows (Khuyên dùng)
Nhấp đúp vào file [`CHAY_HE_THONG.bat`](CHAY_HE_THONG.bat). Script sẽ tự động bật máy chủ cục bộ ở cổng `8080` (qua Python) và mở trình duyệt tại địa chỉ `http://localhost:8080`.

### Cách 2: Chạy bằng Python
```bash
python -m http.server 8080
```
Sau đó mở trình duyệt và truy cập: **http://localhost:8080**

### Cách 3: Chạy bằng Node.js
```bash
npx serve . -p 8080
```

### Cách 4: Sử dụng VS Code Live Server
1. Mở thư mục dự án bằng Visual Studio Code.
2. Nhấp chuột phải vào `index.html` → chọn **Open with Live Server**.

*(Lưu ý: Hệ thống tải `three@0.160.0` từ CDN `cdn.jsdelivr.net`, nên cần có kết nối Internet ở lần mở đầu tiên.)*

---

## 🧪 Gợi Ý Kịch Bản Kiểm Tra & Vận Hành (Demo)

1. **Vận hành dây chuyền tự động (`AUTO DEMO`):**
   * Nhấn nút bật nguồn hệ thống (`SYSTEM POWER`), sau đó bấm **`AUTO DEMO`**.
   * Quan sát đồng bộ toàn tuyến: kẹo từ máy Flow-Wrap đi qua Camera Cognex → thanh lỗi `NG` bị xilanh gạt vào thùng phế phẩm → Delta 4-DOF bám băng tải động gắp thanh `OK` xếp cụm 4 thanh → Arm 6-DOF đóng thùng 2 lớp → dán thùng, in date, quét Barcode → Palletizer xếp thùng lên pallet cho AGV chở vào kho.
2. **Kiểm tra lập trình & theo dõi dòng chạy trực tiếp trên 3 Teach Pendant:**
   * Mở tay cầm của **Delta 4-DOF**, **Arm 6-DOF**, hoặc **Palletizer 6-DOF** (chọn chế độ `Float` nếu muốn vừa xem mô hình 3D vừa quan sát tay cầm).
   * Khi chạy `AUTO DEMO`, bảng code sẽ tự động highlight dòng lệnh đang thực thi theo thời gian thực; riêng trên **Delta 4-DOF** có thanh telemetry `VR[1]` và `LNTK[1]` cập nhật liên tục tọa độ kẹo và xung Encoder.
   * Có thể tạm dừng Auto để tự viết code mới (bấm `✏️ SỬA CODE TỰ DO`), thêm/sửa tọa độ biến (`P[1..N]` / `P000..P0xx`), bắt tọa độ trực tiếp từ robot 3D (`TEACH`) và nhấn chạy thử 1 lần hoặc chạy lặp liên tục.
3. **Thao tác Camera & Kiểm tra an toàn:**
   * Chọn nhanh các góc camera (Overview, Delta, Arm, Palletizer, Cabinet, AGV...) hoặc dùng chuột + phím mũi tên (`Shift` tăng tốc, `Space/C` lên/xuống) ở chế độ **Fly/Free Cam**.
   * Thử mở tab **Vision PIP**, **Đồ thị MATLAB**, **Kỳ dị `det(J)=0`**, **FSU Guard**, hoặc kích hoạt lỗi trong **Fault Lab** (mở cửa bảo trì, kẹt barcode) để quan sát cơ chế liên động an toàn.
