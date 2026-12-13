# Mô phỏng SITL + Gazebo cho đội Solo

Thiết kế và lý do: [docs/sim_plan.md](../docs/sim_plan.md). Thư mục này tự chứa. Image Pi, luồng
deploy và `ros2_ws/src/solo_mpc_hardware` không bị sửa. Ngoài `sim/`, chỉ có sửa DDS
`maxInitialPeersRange` và các thay đổi chung của Phase 0 (xem mục 5).

```text
gz (.200)      Gazebo Harmonic (world line_2obs) + 3x ArduCopter 4.5.3 SITL (JSON lock-step)
               + ros_gz_bridge + scan_restamp  -> /soloN/scan, /sim/soloN/ground_truth, /sim/clock
solo1..3       image Pi (docker/Dockerfile, amd64): mavlink-router (UDP thay UART), bridge,
(.101-.103)    controller + solo_link (solo_start.sh), cpuset riêng, quota CPU tùy chọn
gcs (.100)     vai laptop: swarm_origin, swarm_commander, kịch bản + chấm điểm
netem-*        sidecar trong namespace mạng của gcs/soloN: chỉ trễ/mất gói tới .100-.103
rviz           (--gui) RViz trong namespace mạng + IPC của gcs
```

## 1. Yêu cầu

- Docker + compose v2, runtime `nvidia` (gpu_lidar cần GPU; thiếu GPU thì RTF chỉ ~0,65).
- Kernel có `sch_netem`, `sch_prio`, `cls_u32` (tự nạp khi dùng).
- Lần đầu: `bash sim/run.sh build` (lock x86, image solo amd64, gz, netem). Image gz build
  ArduCopter từ tag `Copter-4.5.3` và ardupilot_gazebo, mất khoảng 15–20 phút.

## 2. Cách dùng

```bash
bash sim/run.sh up [--uavs 1|3] [--net ideal|field|degraded] [--cpu on|off] [--gui]
                   [--physics gazebo|sitl] [--no-mpc]
bash sim/run.sh status            # container, link, controller, tần số scan, RTF (đừng gọi ngay trước scenario, xem 4.1)
bash sim/run.sh scenario          # pilot ảo + START + chấm điểm -> RESULT: OK/FAILED/INVALID
bash sim/run.sh scenario --interactive   # chỉ cất cánh + giữ cần; sau đó tự bấm trong commander
bash sim/run.sh scenario --bag    # như trên + ghi rosbag để xem lại (mục 2.1)
bash sim/run.sh commander         # swarm_commander (curses) trên gcs: G, p 30,0 Enter, m, SPACE
bash sim/run.sh check [--uav N]   # Phase 1: vòng MAVLink + timeout GUIDED của FC
bash sim/run.sh down
bash sim/tests/run.sh             # hồi quy audit 3.1 (không cần container)
bash sim/tools/matrix.sh          # ma trận 3 profile mạng x CPU on/off -> runs/sim/matrix_*.md
```

- `--physics sitl`: SITL tự mô phỏng (không Gazebo, không LiDAR). Dùng cho vòng MAVLink (Phase 1).
- `--uavs 1`: solo1 xuất phát ở (0, 0), stack MPC chế độ 1 UAV (`/mpc/enable`).
- `--gui`: GUI Gazebo và RViz (`rviz/laptop.rviz`) qua X11.
- Log: `runs/sim/gz/latest/` (gz, SITL, bridge), `runs/sim/soloN/mpc/<ngày>/` (mpc.jsonl,
  solo_link.jsonl, optimizer-inputs), `runs/sim/gcs/scenario/*.json` (kết quả kịch bản).

Kịch bản `line_avoid`: xuất phát (0,−3), (0,0), (0,3), cất cánh 2,0/2,7/3,4 m rồi LOITER (pilot ảo
qua SITL serial1, RC override giữ cần giữa). Commander gửi STOP+GUIDED, đích (30, 0), START khi
`swarm_gate.preflight` báo ALL READY. Đạt khi mọi UAV vào bán kính 3 m quanh đích trong 120 s, khoảng
cách giữa UAV ≥ 1 m (3D, ground truth), cách mặt trụ ≥ 0,5 m. RTF < `SIM_MIN_RTF` (0,80, xem mục 4) thì INVALID. Thời gian tới đích và
timeout 120 s tính theo **thời gian mô phỏng** (`/sim/clock`).

### 2.1 Ghi bag và xem lại trên máy cá nhân

Server chỉ có SSH, nên GUI xem bằng cách ghi rosbag trên server rồi phát lại trên laptop. Các run
trước đây **không** có bag (chỉ có log jsonl), cần chạy lại với `--bag`.

**1. Ghi trên server**

```bash
bash sim/run.sh up --uavs 3 --net ideal
bash sim/run.sh scenario --bag    # -> bag: runs/sim/gcs/bags/sim_<ngày_giờ>_<net>_<cpu>
bash sim/run.sh down
```

`--bag` chạy hai tiến trình trong container gcs, cả hai tự dừng khi scenario kết thúc, kể cả khi lỗi:
- `ros2 bag record`, định dạng sqlite `.db3`. Image không có plugin mcap.
- `scenario/viz_helper.py`, chỉ phục vụ hiển thị, stack không dùng. Nó phát:
  - `/sim/obstacles`: trụ, vùng đích bán kính 3 m, biên field.
  - TF tĩnh `soloN/base_link → soloN/lidar_link`, để đặt scan vào đúng vị trí.
  - `/sim/soloN/gt_pose` và `/sim/soloN/gt_path`: ground truth Gazebo, đóng lại stamp theo giờ thực trong frame `world`.
    `/sim/soloN/ground_truth` gốc mang stamp thời gian mô phỏng nên RViz bỏ qua khi phát lại. Topic gốc vẫn được ghi để vẽ đồ thị.

Bag 3 UAV khoảng 0,5 MB/s, tức khoảng 45 MB cho một run 80 s. Bag có:
- TF, LiDAR 3 UAV.
- `/uavN/mpc/{pose,velocity,path,prediction,corridor,trajectory,status,link_status,shared_plan}`.
- Mode, armed, rel_alt, link_ok, goal, `/swarm/mission_cmd`.

Không ghi `/sim/clock` và topic kiểu `mavros_msgs`.

Không dùng `--bag` khi đo ma trận với `field`/`degraded`. Recorder là thêm một participant DDS, làm tăng số gói đi qua netem. Mô hình mất gói được hiệu chỉnh theo `PKT_RATE` (mục 4), nên khi có recorder burst sẽ lệch. Với `ideal` thì không ảnh hưởng.

**2. Tải về laptop** (Linux/macOS, hoặc PowerShell trên Windows 10+ đều có `scp`):

```bash
scp -r <user>@<server>:~/phongna/solo_ros/runs/sim/gcs/bags/sim_<ngày_giờ>_ideal_off .
# hoặc rsync -av --partial <user>@<server>:~/phongna/solo_ros/runs/sim/gcs/bags/ ./bags/
```

**3a. Xem bằng Foxglove** ([foxglove.dev](https://foxglove.dev), có bản desktop cho mọi OS):
- Mở file `.db3` (Open local file). Chưa thử trên máy thật.
- File `.db3` không chứa định nghĩa message, nên Foxglove chỉ giải mã được kiểu chuẩn. Bag chỉ có kiểu chuẩn: std/geometry/sensor/nav/visualization/tf2/trajectory_msgs.
- Nếu Foxglove báo lỗi với `.db3`: trên máy có ROS 2 Humble, cài `ros-humble-rosbag2-storage-mcap` rồi `ros2 bag convert` sang mcap.
- Dùng panel 3D, fixed frame `world`, bật `/sim/obstacles`, `/sim/soloN/gt_path`, `/soloN/scan`, `/uavN/mpc/prediction`.
- Dùng panel Plot cho `/sim/soloN/gt_pose` hoặc `/uavN/mpc/velocity`.

**3b. Xem bằng RViz** (laptop Linux có X11, cần ROS 2 Humble hoặc Docker):

```bash
bash sim/tools/play_sim_bag.sh ./sim_<ngày_giờ>_ideal_off [rate]   # vd. rate 2 = nhanh gấp đôi, lặp vô hạn
```

- Có `/opt/ros/humble`: chạy `rviz2` trực tiếp.
- Không có: tự build image `solo_viz` từ `docker/Dockerfile.viz`. Lần đầu mất khoảng 3 phút.
- Domain 88, chỉ localhost, nên không lẫn với đội bay thật.
- Cấu hình `sim/rviz/sim.rviz`:
  - Màu: solo1 đỏ, solo2 xanh lá, solo3 xanh dương.
  - Vết ground truth: màu đậm.
  - Đường plan: mờ.
  - Dự đoán MPC: vàng.
  - Corridor tắt sẵn.
- Script cần repo trên laptop, chỉ dùng `sim/rviz/` và `docker/`.
- Đã thử trên server với Xvfb và bag 3 UAV (2026-12-13), hiển thị đủ. Bag 1 UAV chưa thử.

Cách khác:
- `ssh -X` chạy RViz từ xa: rất chậm vì OpenGL.
- Xem lại state Gazebo (`gz sim` record/playback): cần Gazebo Harmonic và model trên laptop. Chưa làm.

## 3. Cấu trúc

| Đường dẫn | Vai trò |
|---|---|
| `compose.yml`, `.env.sim` | dịch vụ, IP, cpuset, quota, profile mạng |
| `run.sh` | lệnh build/up/status/scenario/commander/check/down |
| `solo_start.sh` | tiến trình chính của container Pi: autostart.sh + solo.launch.py |
| `config/` | fleet/field/settings cho sim (`base:` swarm_setpoint.yaml), param SITL |
| `gz/` | Dockerfile (SITL, Gazebo), start.sh, world `line_2obs`, model `quad_lidar`, scan_restamp |
| `scenario/` | pilot.py, line_avoid.py, metrics.py, status.py, mavlink_check.py, viz_helper.py (`--bag`) |
| `netem/` | sidecar netem: apply.sh và profile ideal/field/degraded |
| `tests/` | hồi quy audit 3.1 ở mức solver |
| `tools/` | lock x86, kiểm DDS peers, ma trận Phase 4, play_sim_bag.sh (phát lại bag trên laptop) |
| `rviz/sim.rviz` | cấu hình RViz cho bag sim |
| `locks/mpc-py310-x86_64.lock` | cùng phiên bản với lock aarch64 (`tools/make_x86_lock.sh --check`) |

## 4. Kết quả và phát hiện (2026-12-13)

**Phase 0, DDS.** Hai container × 8 tiến trình: với `maxInitialPeersRange` 4 chỉ 48/64 cặp
khác máy thấy nhau, như audit. Với 32 thấy đủ 64/64. Image sim chạy pytest gói: 25 passed.

**Phase 1, MAVLink (`--physics sitl`).**
- Ngừng SET_POSITION_TARGET vận tốc 1 m/s: ArduCopter 4.5.3 tự dừng sau khoảng 3,6 s, tức timeout
  GUIDED khoảng 3 s rồi phanh.
- Bridge (cmd_timeout 0,5 s): xuống dưới 0,5 m/s sau 1,6 s.

**Phase 2, Gazebo + LiDAR, 1 UAV.**
- Cần `NVIDIA_VISIBLE_DEVICES`. Không có GPU, gpu_lidar render bằng CPU, RTF 0,65 và scan 6,5 Hz.
  Có GPU: RTF 1,00, scan 10 Hz.
- LiDAR đặt cao 0,10 m thay vì 0,04 m của Solo. Ở 0,04 m mọi tia trúng vòm Iris (vòm cao tới
  0,047 m) và controller báo `insufficient_valid_scan`. `sim_settings.yaml` đặt `lidar_mount`
  tương ứng.
- Chiếu scan ra world bằng pose của controller khi yaw 0°, 30° và −60° ENU: điểm trúng nằm đúng mặt
  trụ (±0,05 m), pose MPC khớp Gazebo trong 3 cm và 1,5°.
- **Bước vật lý 1,25 ms** (`line_2obs.sdf`), khác 1 ms của plan.
  - Bảng dưới là kết quả đo, chưa có giải thích đầy đủ cho từng bước.
  - Đo với 3 UAV: vòng chính gz tốn khoảng 1,4 ms thời gian thực cho mỗi bước, gần như không phụ
    thuộc kích thước bước, và **không đổi khi bỏ gpu_lidar** (RTF 0,90 ở 1,25 ms). Chi phí nằm ở
    trao đổi lock-step với 3 SITL và vật lý.
  - CPU host còn rảnh (lõi 0–11 dùng 11–16 %, mỗi SITL khoảng 2 %), GPU 0 %.

  | bước | RTF 3 UAV | FC | ghi chú |
  |---|---|---|---|
  | 1 ms | 0,73 | đúng | luồng chính gz 93 % một lõi |
  | **1,25 ms** | **0,89 khi đứng đất, 1,00 khi bay** | **đúng** | **đang dùng** |
  | 1,5 ms | 1,00 | "GPS 1: not healthy" khi arm | bay hết nhiệm vụ bình thường |
  | 2 ms | – | ~333 Hz, "Main loop slow" | FC từ chối arm |
  | 2,5 ms | 1,00 | ~287 Hz, "Main loop slow" | bám vận tốc kém, link lost |

  - Trên máy lab, 3 UAV không thể đồng thời có RTF ≥ 0,95 (ngưỡng của plan) và FC đúng.
  - **Quyết định 2026-12-13: hạ ngưỡng RTF xuống 0,80** (`SIM_MIN_RTF` trong `.env.sim`, tham số
    `--min-rtf` của `line_avoid`).
    - Ở 1,25 ms, RTF đứng đất là 0,87–0,90; profile degraded có thể bớt thêm 0,02–0,03.
    - Khi bay, RTF lên 1,00, có lẽ vì hết va chạm với mặt đất.
    - Trên máy nhanh hơn khoảng 7 %, nên đặt lại 0,95.
  - **Thời gian được chỉnh cho RTF < 1:**
    - Thời gian tới đích, `moving_after_start_s` và `--timeout` tính theo giây mô phỏng. Pose lấy
      stamp của Gazebo; START (giờ thực) được đổi sang giờ mô phỏng qua các mẫu `/sim/clock`.
    - Thời gian chờ thực được nới thành `timeout / min_rtf`.
  - **Thời gian giữ nguyên, có chủ ý:**
    - Mọi timeout của stack (`*_sim`, `*_wall`, `link_timeout_wall`), `control_period`, quota CPU
      và netem. Chúng chạy theo đồng hồ thực (`use_sim_time false`), cả trên Pi lẫn trong sim, và
      là thứ đang được kiểm tra. Đổi chúng trong `sim_settings.yaml` là kiểm tra một cấu hình khác
      cấu hình bay thật.
    - Chỉ luồng của FC/GPS/LiDAR chậm theo RTF. Ở RTF 0,8, khoảng cách heartbeat thành 1,25 s
      (bridge cho 3 s), vị trí ~10 Hz (bridge cho 1 s), scan 8 Hz (`sensor_timeout_sim` 0,5 s).
      `link_ok` do bridge phát theo timer thực 1 Hz. Mọi khoảng đều còn dư.
    - Hệ quả: khi RTF < 1, controller có nhiều chu kỳ hơn trên mỗi giây mô phỏng (thời gian tính
      toán và trễ mạng cũng ngắn hơn tương ứng). Điều này hơi có lợi cho controller.
  - Phương án khác là `max_step_size` 0.0015: RTF 1,0, bay bình thường, nhưng mọi FC báo
    "GPS 1: not healthy" khi arm, nên `line_avoid` đánh INVALID (`pilot.SIM_FAULTS`).
  - Kết quả 1 UAV ở 2,5 ms (2 lần FAILED: bò chậm, sát trụ 2) là **artifact của sim** (FC ~287 Hz),
    không phải hành vi controller.
- `line_avoid` đánh dấu INVALID khi:
  - RTF đo 10 s trước khi cất cánh < `min_rtf`;
  - RTF trong lúc chấm điểm < `min_rtf`;
  - lỗi ở bước chuẩn bị (link, GUIDED…) mà RTF cả lần chạy < `min_rtf`;
  - bất kỳ FC nào báo "Main loop slow" hoặc "GPS 1: not healthy" (`pilot.SIM_FAULTS`).
- 1 UAV (0,0) → (30,0), RTF 1,0, FC đúng: **OK** cả 3 lần.
  - 1 ms: tới đích sau 57 s và 78 s, cách trụ tối thiểu 3,9 m và 5,2 m.
  - 1,25 ms: tới đích sau 82 s, cách trụ tối thiểu 4,2 m.
  - Đường đi vòng rộng về phía −y (y ≈ −7 đến −9). Trụ 1 nằm trên đường thẳng, trụ 2 lệch +1,5 m.
  - Lần 78 s: 30 s đầu UAV chỉ chạy 0,1–0,2 m/s rồi mới lên 0,7 m/s. Kế hoạch MPC vẫn tăng tốc tới
    0,7 m/s trong horizon, nhưng lệnh gửi đi là vận tốc bước kế tiếp, luôn ≈ vận tốc đo + 0,05 m/s.
    Mỗi chu kỳ MPC khởi tạo lại từ vận tốc đo, nên gia tốc thực tế phụ thuộc độ trễ bám vận tốc của
    FC.
  - Đây chỉ là quan sát ở 1 ms. Nên kiểm tra trên log bay thật của Solo.

**Phase 3, 3 UAV.**
- Toàn bộ quy trình chạy: origin chung, cất cánh lệch tầng, G, p 30,0, ALL READY, START được cả 3
  link xác nhận.
- **Độ cao:** solo_link **không** đưa đàn về 3 m. Mỗi UAV giữ độ cao lúc enable
  (`hold_altitude` 2,00/2,70/3,43 m trong solo_link.jsonl), vì swarm_setpoint đặt
  `enable_altitude_range: [0.5, 6.0]`. `flight_altitude: 3` chỉ dùng khi không có dải này. Hệ quả:
  các tầng khác nhau được giữ trong suốt nhiệm vụ.
- Lần chạy 3 UAV hợp lệ đầu tiên (1,25 ms, ideal, CPU off; RTF 0,895 trước khi bay, 1,00 khi
  bay; FC sạch): **FAILED**.
  - solo1 tới đích sau 50 s, solo2 sau 86,6 s (giây mô phỏng).
  - solo3 xuất phát ở y = +3 nhưng chạy sang tận (6,1, −11,3), ra ngoài sân, và bị
    `outside_geofence` giữ lại.
  - Khoảng cách UAV nhỏ nhất 1,085 m, cách trụ tối thiểu 2,77 m, 0 chu kỳ nhánh dừng, 0 chu kỳ lỗi.
- Các lần trước đó chưa hợp lệ hoàn toàn (xem bảng bước vật lý). Những lần đã bay hết nhiệm vụ:

  | bước | RTF | khoảng cách UAV nhỏ nhất | UAV không tới đích |
  |---|---|---|---|
  | 1 ms (lần đầu) | 0,73 | 1,078 m | solo2 |
  | 1 ms, CPU off | 0,73 | 0,955 m | solo3 |
  | 1 ms, CPU on | 0,73 | 0,96 m | solo2 |
  | 1,5 ms (GPS lỗi lúc arm) | 1,00 | 1,086 m | solo2 |
  | 1,5 ms (GPS lỗi lúc arm) | 1,00 | 1,054 m | solo2 (tới y −10,2 rồi quay lại, hết giờ ở x 23) |
  | 1,5 ms (GPS lỗi lúc arm) | 1,00 | 1,464 m | không (cả 3 tới đích: 86/71/73 s), trụ ≥ 1,06 m |

  - Ở lần 1 ms đầu và lần 1,5 ms đầu (đã kiểm tra log), một UAV bị đẩy ra ngoài sân khi các UAV tránh
    nhau: solo2 chạy từ (0,0) tới (5,8, −11,3), lần sau tới (18, −11), vượt ylim −10.
  - solo_link dừng do `outside_geofence` (đúng thiết kế), nhưng UAV đứng yên ở đó tới hết giờ: MPC
    muốn quay lại còn solo_link không gửi lệnh ngoài geofence.
  - Hai lần ở 1 ms có khoảng cách < 1 m, dưới ngưỡng đạt. Điều này khớp hướng với audit 3.1: nhánh
    dừng không giữ được 1 m (`tests/test_audit_3_1.py`).
  - Hiện tượng bị đẩy ra ngoài sân đã lặp lại trong lần chạy hợp lệ (solo3 ở trên). Đây là phát
    hiện về controller; sim không chỉnh controller.
- `moving_onset_spread_s` (3–5 s) là độ lệch thời điểm bắt đầu chạy > 0,2 m/s. Nó gồm cả phản
  ứng của controller, không phải độ lệch START. START tự nó được xác nhận cùng `t_start` trên cả 3
  link.

**Phase 4, mạng và CPU.**
- netem chỉ áp lên traffic tới .100–.103. Với profile `field`, RTT ping solo1→solo2 trung bình
  11,6 ms (max 49 ms), tới gz 0,013 ms. DDS giữa các container đi qua UDP/eth0 (`ipc: private`
  chặn SHM).
- **Hiệu chỉnh lại mất gói (2026-12-13).** Profile giờ khai báo theo thời gian: `DELAY`, `LOSS_PCT`,
  `GAP_S`. `apply.sh` đổi chúng thành tham số Gilbert–Elliott p/r theo tốc độ gói của từng container
  (`GCS_PKT_RATE`, `SOLO_PKT_RATE` trong `.env.sim`).
  - Bản đầu cố định p/r cho 200 gói/s. Thực tế khi 3 controller chạy, mỗi solo gửi khoảng 3 200 gói/s
    và gcs khoảng 1 000 gói/s. Vì vậy cứ khoảng 2 s lại có một đợt mất gói, gấp khoảng 15 lần đo
    thực địa.
  - field: mất 1 % theo đợt ~0,3 s, khoảng 30 s một đợt, đúng như audit (mất ~1 %, khoảng trống
    dài nhất 321 ms trong 40 s, đo trên stream best-effort).
  - degraded: mất 5 % theo đợt ~0,5 s, khoảng 10 s một đợt (không lấy từ phép đo).
- **Phát hiện: một đợt mất gói 0,3 s làm topic reliable của stack đứng 1,7–2,4 s** (đo
  `/uavN/mpc/link_status` tại gcs khi đang treo). Với degraded, khoảng đứng lên tới 5–8 s.
  - Đây là cơ chế phục hồi của DDS reliable: chờ heartbeat/NACK sau khi mất gói. Pi thật cũng chịu
    như vậy, không phải lỗi sim.
  - Các cổng độ tươi 0,5 s (`state_timeout_sim`, `command_timeout_sim`) cần mọi link và controller
    cùng tươi một lúc. Vì vậy G/START khó qua dưới Wi-Fi kém.
  - Hướng xử lý nằm ngoài sim, chưa thử: chu kỳ heartbeat của Fast DDS, QoS best-effort cho
    status, hoặc nới các timeout gate.
- Kịch bản bắt chước người điều khiển: chỉ bấm G khi mọi link đều xanh (tươi, armed, cao ≥ 0,5 m),
  thử G tối đa 5 lần, thử START (`m`) tối đa 3 lần. Số lần START ghi ở `start_attempts`.
- Quota CPU (chu kỳ 10 ms, đo solver p95 trong mpc.jsonl, 3 UAV, bước 1 ms; quota chỉ ảnh hưởng
  container solo, không phụ thuộc bước vật lý):

  | quota/10000 | 3000 | 5000 | 6500 | 7000 | 9000 | không |
  |---|---|---|---|---|---|---|
  | solver p95 ms | 119 | 49 | 30 | 27 | 19 | 14 |

  - Pi 4B: `PI4_CPU_QUOTA=5800` (≈ 39 ms).
  - Pi 5B: `PI5_CPU_QUOTA=10000` là **ước lượng** (≈ 16 ms, giả định Pi 5 nhanh khoảng 2,5 lần
    Pi 4). Để hiệu chỉnh: chạy `bench_solver` trên Pi 5 với `runs/sim/soloN/mpc/*/optimizer-inputs`.
  - p95 cả chu kỳ không khớp được đồng thời với 57 ms của Pi. Trên máy lab, mapping/IPC đã tốn
    khoảng 28 ms/chu kỳ khi không có quota (Pi khoảng 18 ms).
  - `bench_solver` riêng lẻ cần quota thấp hơn nhiều (3000 → 39,6 ms), vì trong stack thật quota
    được chia cho bridge, solo_link, DDS…
- Ma trận: xem mục 4.1.
- Hồi quy audit 3.1 (`tests/test_audit_3_1.py`) tái hiện đúng bảng audit: 0,782/0,180,
  1,000/0,475, 1,000/0,651 m. Tính chất an toàn "cả hai nhánh ≥ 1 m" là `xfail(strict)`. Khi sửa
  controller, test sẽ XPASS rồi fail để nhắc bỏ marker.

### 4.1 Ma trận Phase 4

Cấu hình: bước 1,25 ms, `SIM_MIN_RTF` 0,80, thời gian theo giây mô phỏng, netem hiệu chỉnh theo
tốc độ gói, mỗi ô 2 lần. Log từng ô: `runs/sim/matrix_<ngày>/`.
- ideal: `matrix_20261213_161157`.
- field/off: `matrix_20261213_165802`.
- field/on và degraded: `matrix_20261213_171915`, `_172534` (đã có bước chờ link xanh trước G).

| net | CPU | lần 1 | lần 2 |
|---|---|---|---|
| ideal | off | **OK**: tới đích 77/54/107 s, UAV ≥ 1,23 m | **OK**: 79/58/76 s, ≥ 1,31 m |
| ideal | on | **OK**: 75/78/57 s, ≥ 1,03 m | FAILED: khoảng cách UAV 0,874 m |
| field | off | **OK**: 56/59/99 s, ≥ 1,11 m, 9–12 chu kỳ lỗi/UAV | FAILED: 0,893 m; solo3 không tới |
| field | on | FAILED: START bị chặn (link lost, stale controller) | FAILED: solo3 không tới; 47–132 chu kỳ lỗi/UAV |
| degraded | off | FAILED: START bị chặn 90 s (link lost cả 3) | INVALID: RTF 0,79 |
| degraded | on | FAILED: START bị chặn | FAILED: START bị chặn |

- Trụ: mọi lần bay đều cách trụ ≥ 2,5 m. Không có chu kỳ nhánh dừng (`stop_plan`) nào.
- **Khoảng cách UAV < 1 m:** 2/7 lần bay (0,874 m và 0,893 m). Khớp hướng với audit 3.1.
- **Bị đẩy ra ngoài sân / không tới đích:** 3/7 lần bay, như mô tả ở Phase 3.
- **Mạng kém:**
  - field: START qua được 3/4 lần.
  - degraded: không lần nào qua được cổng START. Nguyên nhân là các khoảng đứng của DDS reliable
    (xem trên).
  - Với field + giới hạn CPU, số chu kỳ lỗi của controller tăng mạnh (47–132 mỗi UAV, so với 0
    khi ideal).
- RTF trước khi bay giảm theo profile mạng (ideal 0,89; field 0,87–0,88; degraded 0,79–0,85), dù
  netem không áp lên gz. Chưa rõ nguyên nhân. Khi bay, RTF là 1,0.
- `run.sh status` gọi ngay giữa `up` và `scenario` từng làm 24/24 ô hỏng ở bước chuẩn bị;
  `matrix.sh` không còn gọi nó. Nguyên nhân chưa rõ.
- Các ma trận cũ (`matrix_20261213_011336`, `_020250`, `_023434`) không dùng được, xem lý do ở
  trên và ở Phase 2.

## 5. Thay đổi ngoài `sim/`

- `docker/fastdds_profile.sh`: transport UDPv4 + SHM do người dùng khai báo, với
  `maxInitialPeersRange` (`FASTDDS_PEERS_RANGE`, mặc định 32). Đây là sửa DDS duy nhất theo plan.
- `docker/autostart.sh`: đầu vào mavlink-router lấy từ `MAVLINK_SOURCE`, mặc định giữ
  `/dev/ttyAMA0:921600` như trên Pi.
- `docker/Dockerfile`: build-arg `MPC_LOCK`, mặc định giữ lock aarch64.
- `docker/Dockerfile`: `mavlink-routerd --help` → `--version`. Đây là **lỗi có sẵn, nằm ngoài
  plan**: `--help` thoát với mã 1 nên bước kiểm tra làm hỏng build image ở mọi nơi, kể cả Pi.

## 6. Giới hạn

- Động lực học Iris (ardupilot_gazebo), không phải Solo. Firmware giống nhau (4.5.3), nhưng
  `config/sitl/solo_control.parm` còn trống vì chưa có bản export param của Solo thật.
- LiDAR cao 0,10 m thay vì 0,04 m. Tất cả container dùng chung đồng hồ, nên không kiểm được lỗi
  Chrony. Không mô phỏng camera/AprilTag; kịch bản dùng chế độ setpoint.
- Quota Pi 5B chưa có số đo. Thời gian mapping/IPC của x86 khác Pi.
- Bước vật lý 1,25 ms thay vì 1 ms. Ngưỡng RTF 0,80 thay vì 0,95 (quyết định của người dùng, xem
  Phase 2).
- `--gui` (Gazebo GUI + RViz) mới kiểm tra cấu hình compose, chưa mở thử cửa sổ.
- `mavlink_check` dưới Gazebo đọc tốc độ từ bridge không ổn định (−0,07/−0,02 m/s, có lần 2,75 m/s
  khi bật MPC). Chưa rõ nguyên nhân. Với `--physics sitl` thì số đọc bình thường.
- netem `field` là mô hình xấp xỉ từ một phép đo 40 s. `degraded` không lấy từ phép đo.
