# Plan: mô phỏng ArduPilot SITL + Gazebo cho 3 Solo

**Ngày 12/12/2026 · nhánh `feature/sitl-sim` (tách từ `feature/rust-mpc-backend`, commit 94704c8)**

Mục tiêu: trước khi bay thật, chạy chính stack của Pi (image `solo`, bridge MAVLink, MPC Rust, DDS) với
3 UAV ảo trong ArduPilot SITL + Gazebo. Mô phỏng có cả delay compute và delay mạng. Bài demo: 3 UAV
đi thẳng và né 2 vật cản phía trước.

Nguyên tắc: **giữ nguyên image và quy trình deploy lên Pi. Toàn bộ phần mô phỏng nằm trong `sim/`.**
Phần sim chạy chính image `solo` trên máy lab, gồm 3 container đóng vai 3 Pi.

## 1. Các quyết định đã chốt

| Mục | Lựa chọn |
|---|---|
| Vị trí | `solo_ros/sim/`, tự chứa. Image `gz` build trên jammy + ROS Humble + Fast DDS, cùng distro và cùng DDS với image Pi |
| Container "Pi" | Dùng chính image `solo` từ `docker/Dockerfile`, build cho amd64 |
| Firmware | **ArduCopter 4.5.3**, cùng bản với cả 3 Solo thật. SITL build từ tag `Copter-4.5.3` |
| Compute delay | Chỉ giới hạn CPU bằng cpuset + `cpu_quota`, với `cpu_period=10000`. solo1 theo Pi 4B. solo2 và solo3 theo Pi 5B |
| Network delay | Sidecar netem với các profile `ideal`, `field` và `degraded`, lấy số từ `audit_dds_2026-12-12.json` |
| Sửa code ngoài `sim/` | Chỉ sửa lỗi DDS `maxInitialPeersRange`. Các lỗi khác trong audit để sim tái hiện, không sửa trong đợt này |
| Mạng sim | Subnet riêng `10.77.2.0/24`, IP lấy từ `sim/.env.sim`. Không trùng `192.168.2.0/24` của sân thật |
| Demo | Xuất phát hàng ngang (0,−3), (0,0), (0,3). Đích (30,0). 2 trụ r=0,4 m, cao 6 m, tại (10,0) và (20,1,5) |
| Hiển thị | Mặc định headless. Cờ `--gui` mở GUI Gazebo (X11, GPU NVIDIA) và RViz |
| Pilot | Script tự động. `--interactive` chỉ cất cánh, sau đó bạn tự bấm phím trong `swarm_commander` |
| Lock Python x86 | Đặt ở `sim/locks/`. Dockerfile nhận đường dẫn qua build-arg `MPC_LOCK` |
| Pi thật trong vòng mô phỏng | Chưa làm đợt này. Thiết kế đã sẵn để sau chỉ cần đổi `.env.sim` |

**Ràng buộc:**
- `ros2_ws/src/solo_mpc_hardware` và `docker/mpc-py310-aarch64.lock` được sinh bởi
  `export_hardware.py` của repo `mpc_gz`. Script này xóa những file nó không export.
- Vì vậy **sim không sửa gì trong `solo_mpc_hardware`**. Cấu hình, node phụ và lock x86 đều nằm trong `sim/`.

**Máy chạy sim:**
- Ubuntu 24.04 native, 28 core, 31 GB RAM.
- RTX 5050, Docker 29 có runtime `nvidia`.
- Kernel có `sch_netem`.

## 2. Kiến trúc

```text
Docker network "simnet" 10.77.2.0/24  (IP .100–.103 giữ đúng đuôi như sân thật)

┌─ gz (.200) · cpuset riêng ─────────────────────┐
│ Gazebo Harmonic: world đường thẳng + 2 trụ      │
│ 3x ArduCopter 4.5.3 SITL (-I0..2, SYSID 1..3)   │──MAVLink UDP (không delay, thay UART)──┐
│ ros_gz_bridge + scan_restamp → /soloN/scan      │──LaserScan (không delay, cảm biến cục bộ)┤
│ ground truth pose → /sim/ground_truth           │                                         │
└─────────────────────────────────────────────────┘                                         ▼
┌─ solo1 (.101) ─┐ ┌─ solo2 (.102) ─┐ ┌─ solo3 (.103) ─┐   ┌─ gcs (.100) ──────────────┐
│ image solo     │ │ image solo     │ │ image solo     │   │ image solo                │
│ mavlink-router │ │ ...            │ │ ...            │   │ swarm_origin              │
│ bridge         │ │                │ │                │   │ swarm_commander (exec)    │
│ controller+link│ │                │ │                │   │ scenario + metrics        │
│ quota ≈ Pi 4B  │ │ quota ≈ Pi 5B  │ │ quota ≈ Pi 5B  │   └───────────────────────────┘
└───────┬────────┘ └───────┬────────┘ └───────┬────────┘              │
   netem sidecar      netem sidecar      netem sidecar          netem sidecar
   ← chỉ áp lên traffic có đích .100–.103 (DDS "Wi-Fi"); traffic tới/từ .200 đi thẳng
```

- Mỗi "Pi" có network namespace riêng.
- Nhờ vậy `mavlink_backend.py` (bind `127.0.0.1:14540`), `fastdds_profile.sh` và `ROS_PEERS` chạy nguyên như trên Pi.
- Container gz cũng là một participant DDS: `ros_gz_bridge` và `scan_restamp` phát `/soloN/scan`.
  - Vì vậy `ROS_PEERS` trong `.env.sim` phải có **cả IP .200**.
  - Image gz phải dùng cùng `fastdds_profile.sh`, cùng domain và cùng RMW.
  - Sim dùng `ROS_DOMAIN_ID` riêng để không lẫn với ROS Jazzy trên máy host hoặc với Pi thật qua Tailscale.
- Trong compose, gz phụ thuộc mạng của 3 container solo.

## 3. Các bẫy đã biết trong code hiện tại

### Timestamp LiDAR
- `ros_gz_bridge` gắn timestamp theo giờ mô phỏng.
- `controller_node.py` lại so với giờ thực và loại scan cũ hơn `sensor_timeout_sim`. Kết quả là mọi scan thành `stale_scan`.
- Cách xử lý: node `scan_restamp` gắn lại giờ thực.
- Giữ `use_sim_time=false`, vì `solo_link` dùng `time.monotonic()`.

### Real-time
- SITL ở chế độ JSON chạy lock-step với Gazebo, còn stack chạy theo giờ thực.
- Nếu RTF < 1, UAV sẽ phản ứng chậm hơn dự đoán của MPC. Sai lệch đó dễ bị đổ nhầm cho delay.
- Cách xử lý:
  - gz + SITL dùng cpuset không giao với cpuset của các container Pi.
  - Kịch bản ghi RTF và đánh dấu run INVALID nếu RTF < 0,95.

### LiDAR trong Gazebo
- `gpu_lidar` cấu hình giống LD19: khoảng 450 mẫu, 10 Hz, tầm 12 m.
- Đặt theo `lidar_mount` trong `solo.yaml`, nên không phải đổi trục trong code.
- `obstacles` trong YAML sân để rỗng, nên MPC chỉ biết 2 trụ qua LiDAR. Đây đúng là đường ống thật.

### GPS/home
- Mỗi SITL cần home khớp với vị trí spawn trong Gazebo.
- Phase 2 phải xác minh chọn cách nào:
  - dùng chung home, Gazebo gửi pose world;
  - hoặc mỗi SITL một home lệch theo vị trí spawn.
- `origin_mode: fixed` trùng với gốc world.

### Firmware
- Cả 3 Solo thật chạy **ArduCopter 4.5.3**, và SITL dùng đúng bản này. Vì vậy hành vi GUIDED được kiểm chứng trên cùng firmware:
  - timeout lệnh vận tốc, chuyển mode, failsafe;
  - mục 3.2 của audit nêu timeout 3 s "chưa xác minh trên Solo này".
- Phần khác biệt còn lại: khung và động lực học (Iris so với Solo), cùng bộ tham số.
  - Nên xuất bộ param thật từ một Solo bằng QGC.
  - Nạp phần điều khiển (PID, giới hạn tốc độ/gia tốc, WPNAV/PSC, failsafe) vào SITL.
  - Không nạp các phần gắn với phần cứng: compass, IMU, serial.

### DDS
- Lỗi `maxInitialPeersRange=4` sẽ tái hiện trong sim, vì mỗi container có nhiều tiến trình.
- Phase 0 sửa lỗi này. Sim là nơi kiểm chứng bản sửa.

### Giới hạn của sim
- Sim không tái hiện độ lệch đồng hồ giữa laptop và các Pi, vì mọi container chạy trên cùng một đồng hồ.

## 4. Cấu trúc `sim/`

```text
sim/
  README.md
  run.sh                    # sim/run.sh build | up [--net field] [--cpu on] [--gui] | down | scenario [--interactive]
  compose.yml               # name: solo_sim — gz, solo1..3, gcs, netem sidecars
  .env.sim                  # subnet, IP, ROS_DOMAIN_ID, ROS_PEERS (gồm .200), MAVLINK_SOURCE, cpuset/quota
  locks/mpc-py310-x86_64.lock
  tools/make_x86_lock.sh    # sinh lock x86 từ đúng version ghim trong lock aarch64
  gz/Dockerfile             # jammy + Humble + gz Harmonic + ros-humble-ros-gzharmonic + ArduCopter 4.5.3 SITL + ardupilot_gazebo
  gz/start.sh               # gz server + 3 SITL + bridge + restamp + ground truth
  gz/worlds/line_2obs.sdf
  gz/models/quad_lidar/     # iris + gpu_lidar
  gz/scan_restamp.py
  config/sim_fleet.yaml
  config/sim_field.yaml     # origin fixed, xlim [-5,40], ylim [-10,10], starts hàng ngang
  config/sitl/*.parm        # tham số SITL (+ phần điều khiển lấy từ param Solo thật)
  netem/apply.sh, netem/profiles/{ideal,field,degraded}
  solo_start.sh             # /autostart.sh (bridge) rồi solo.launch.py, thay vai mpc_pi.sh
  scenario/line_avoid.py    # pilot ảo + START + chấm PASS/FAIL
  scenario/metrics.py
```

## 5. Lộ trình

### Phase 0: thay đổi dùng chung (Pi giữ nguyên hành vi mặc định)

**File sửa:**
- **`docker/Dockerfile`**: thêm `ARG MPC_LOCK=docker/mpc-py310-aarch64.lock`, đổi `COPY` sang `${MPC_LOCK}`. Build trên Pi không đổi gì.
- **`docker/autostart.sh`**: thay `/dev/ttyAMA0:921600` bằng `${MAVLINK_SOURCE:-/dev/ttyAMA0:921600}`.
- **`docker/fastdds_profile.sh`**: thêm `maxInitialPeersRange`, mặc định 32, đổi được qua env `FASTDDS_PEERS_RANGE`. Đồng thời `git update-index --chmod=+x` để sửa lỗi quyền chạy audit đã nêu.

**File mới:**
- `sim/tools/make_x86_lock.sh`: lấy đúng version ghim trong lock aarch64, chạy `uv pip compile --python-version 3.10 --python-platform x86_64-manylinux_2_35 --generate-hashes`.
- `sim/locks/mpc-py310-x86_64.lock`: kết quả của script trên.
- `sim/run.sh build` báo lỗi nếu hai lock lệch version.

**⚠ Thay đổi có chủ đích duy nhất trên Pi:**
- Sau lần deploy tới, Pi nhận profile DDS mới. File được mount nên không cần rebuild image.
- Discovery dò 32 cổng cho mỗi peer thay vì 4, nên gói unicast lúc khởi động tăng nhẹ.
- Đổi lại, sửa được lỗi chỉ 48/64 cặp liên Pi kết nối được.

**Kiểm tra:**
- Build image `solo` amd64 với `MPC_LOCK=sim/locks/...` chạy qua, kể cả bước tự kiểm Rust và numba.
- Diff version hai lock = 0.
- `bash -n` các script.
- `scripts/test_pi_targets.sh` và các test Python hiện có đều qua.

### Phase 1: vòng MAVLink, chưa có Gazebo

**File:**
- `sim/gz/Dockerfile`: chỉ SITL ArduCopter 4.5.3.
- `sim/compose.yml`, `sim/run.sh`, `sim/.env.sim`, `sim/solo_start.sh`.
- `sim/config/sitl/*.parm`:
  - tắt failsafe throttle/RC, đặt failsafe GCS và arming check hợp lý khi không có RC;
  - `SYSID_THISMAV` từ 1 đến 3;
  - phần điều khiển lấy từ param Solo thật, nếu bạn cung cấp.

**Luồng:**
- SITL `serial0` (udpclient) gửi tới `solo1:14555`.
- Trong solo1, `MAVLINK_SOURCE=0.0.0.0:14555`. mavlink-router chuyển tiếp tới bridge.
- SITL `serial1` dành cho pilot ảo.

**Kiểm tra:**
- `link_status` của solo1 báo connected.
- Script đưa xe vào GUIDED, arm, cất cánh.
- `cmd_vel` làm SITL di chuyển.
- Ngừng `cmd_vel` thì đo được hành vi timeout của 4.5.3.
- `docker compose -f docker-compose.yml config` gốc không đổi.

### Phase 2: Gazebo, world, LiDAR, 1 UAV

**File:**
- Bổ sung vào `sim/gz/Dockerfile`: Gazebo Harmonic, `ros-humble-ros-gzharmonic`, `ardupilot_gazebo`.
- `sim/gz/worlds/line_2obs.sdf`.
- `sim/gz/models/quad_lidar/`.
- `sim/gz/scan_restamp.py`.
- `sim/gz/start.sh`.

**Cần xác minh:**
- `gpu_lidar` chạy headless qua EGL trong container dùng runtime `nvidia`.
- Cách ánh xạ GPS/home khi có nhiều SITL.

**Kiểm tra:**
- Controller không báo `stale_scan`.
- 1 UAV bay từ (0,0) tới (30,0), né 2 trụ, không va chạm.

### Phase 3: 3 UAV, gcs, kịch bản chấm điểm

**File:**
- `sim/config/sim_fleet.yaml`.
- `sim/config/sim_field.yaml`: cần `xlim` mở rộng vì `parse_goal` chặn đích nằm ngoài sân, mà sân hiện chỉ ±25 m.
- `sim/scenario/line_avoid.py`: dùng lại `swarm_gate` và đúng giao thức `/swarm/mission_cmd` + `/target/ground_truth` của `swarm_commander`.
- `sim/scenario/metrics.py`.

**Kịch bản:**
1. Chờ cả đàn báo `origin_ready`.
2. Pilot ảo arm và cất cánh từng con qua `serial1`, lệch tầng 2,0/2,7/3,4 m, rồi chuyển LOITER.
3. Chạy `G`, đặt đích (30,0), rồi `m` (START).

**Chỉ số đo** (từ pose thật của Gazebo, độc lập với stack):
- Khoảng cách nhỏ nhất giữa các UAV.
- Khoảng hở tới trụ: `‖XY − tâm trụ‖ − 0,4 − bán kính UAV`.
- Độ lệch START: thời điểm mỗi UAV bắt đầu chuyển động (tốc độ > 0,2 m/s).
- Số lần controller rơi vào nhánh dừng.
- RTF của Gazebo.

**PASS khi:**
- khoảng cách UAV–UAV ≥ 1,0 m;
- khoảng hở tới trụ ≥ 0,5 m;
- cả 3 UAV vào trong 3 m quanh đích trước 120 s.

Script in `RESULT: OK/FAILED/INVALID`.

**Cần xác minh:** pilot cất cánh lệch tầng trong khi `flight_altitude: 3`, và `starts` z phải bằng `flight_altitude`. Kiểm tra `solo_link` có đưa cả đàn về 3 m sau START không, rồi ghi kết quả vào `sim/README.md`.

### Phase 4: netem và giới hạn CPU

**Netem:**
- 4 sidecar (solo1, solo2, solo3, gcs), mỗi sidecar dùng `network_mode: service:X` và `cap_add: NET_ADMIN`.
- `tc prio` + filter `u32 match ip dst` để chỉ traffic tới .100–.103 bị netem.
- Profile:
  - `ideal`;
  - `field`: khoảng `delay 6ms 8ms distribution paretonormal`, loss khoảng 1%, thêm `gemodel` để tạo khoảng trống khoảng 300 ms như đã đo;
  - `degraded`.

**CPU:**
- cpuset cho các container Pi không giao với cpuset của gz/SITL.
- Hiệu chỉnh quota bằng log thời gian solve của controller và `bench_solver` trên input đã capture.
- Mục tiêu p95: Pi 4B khoảng 39 ms solver / 57 ms cả chu kỳ (3 UAV). solo2 và solo3 theo Pi 5B.

**Kiểm tra:**
- Chạy ma trận 3 profile mạng × có/không giới hạn CPU.
- Run có RTF < 0,95 được đánh dấu INVALID.
- Thêm 3 phản ví dụ khoảng cách 1 m ở mục 3.1 của audit làm bài hồi quy.

### Để sau: Pi thật trong vòng mô phỏng

- Đổi `.env.sim`: Pi thật thay container solo1/solo2, và `MAVLINK_SOURCE` trỏ về SITL trên máy lab.
- Khi đó compute và Wi-Fi đều là thật.
- Cần plan riêng cho định tuyến giữa laptop, Pi thật và SITL, cùng việc đồng bộ Chrony.

## 6. Giới hạn đã biết

- Động lực học Iris trong Gazebo không phải Solo thật. Firmware giống nhau (4.5.3), nhưng khung, động cơ và param phần cứng khác.
- Mọi container dùng chung đồng hồ, nên sim không kiểm được lỗi lệch Chrony.
- Không mô phỏng camera/AprilTag. Bài demo dùng chế độ setpoint.
