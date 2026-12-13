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
cách giữa UAV ≥ 1 m (3D, ground truth), cách mặt trụ ≥ 0,5 m. RTF < 0,95 thì INVALID.

## 3. Cấu trúc

| Đường dẫn | Vai trò |
|---|---|
| `compose.yml`, `.env.sim` | dịch vụ, IP, cpuset, quota, profile mạng |
| `run.sh` | lệnh build/up/status/scenario/commander/check/down |
| `solo_start.sh` | tiến trình chính của container Pi: autostart.sh + solo.launch.py |
| `config/` | fleet/field/settings cho sim (`base:` swarm_setpoint.yaml), param SITL |
| `gz/` | Dockerfile (SITL, Gazebo), start.sh, world `line_2obs`, model `quad_lidar`, scan_restamp |
| `scenario/` | pilot.py, line_avoid.py, metrics.py, status.py, mavlink_check.py |
| `netem/` | sidecar netem: apply.sh và profile ideal/field/degraded |
| `tests/` | hồi quy audit 3.1 ở mức solver |
| `tools/` | lock x86, kiểm DDS peers, ma trận Phase 4 |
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
  | **1,25 ms** | **0,89** | **đúng (chỉ đo với 1 UAV)** | **đang dùng**; 3 UAV bị INVALID |
  | 1,5 ms | 1,00 | "GPS 1: not healthy" khi arm | bay hết nhiệm vụ bình thường |
  | 2 ms | – | ~333 Hz, "Main loop slow" | FC từ chối arm |
  | 2,5 ms | 1,00 | ~287 Hz, "Main loop slow" | bám vận tốc kém, link lost |

  - **Trên máy lab, 3 UAV không thể đồng thời có RTF ≥ 0,95 và FC đúng.** Chọn 1,25 ms để FC luôn
    đúng; mọi lần chạy 3 UAV sẽ bị probe RTF đánh INVALID. Muốn chạy hợp lệ cần máy có lõi đơn nhanh
    hơn khoảng 7 % (RTF 0,95 ở 1,25 ms; khoảng 13 % để đạt RTF 1,0). Một cách khác là chấp nhận ngưỡng RTF thấp hơn, nhưng đó là quyết định thay
    đổi plan.
  - Phương án thứ ba là đổi `max_step_size` thành 0.0015: RTF 1,0, bay bình thường, nhưng mọi FC báo
    "GPS 1: not healthy" khi arm. Vì vậy `line_avoid` sẽ đánh INVALID; nếu chấp nhận thì bỏ chuỗi này
    khỏi `pilot.SIM_FAULTS`.
  - Kết quả 1 UAV ở 2,5 ms (2 lần FAILED: bò chậm, sát trụ 2) là **artifact của sim** (FC ~287 Hz),
    không phải hành vi controller.
- `line_avoid` đánh dấu INVALID khi:
  - RTF đo 10 s trước khi cất cánh < 0,95;
  - lỗi ở bước chuẩn bị (link, GUIDED…) mà RTF cả lần chạy < 0,95;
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
- **Chưa có lần chạy 3 UAV nào hợp lệ hoàn toàn** (xem bảng bước vật lý). Các lần đã bay hết nhiệm
  vụ đều FAILED:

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
  - Đây là phát hiện về controller, cần xác nhận lại bằng lần chạy hợp lệ. Sim không chỉnh controller.
- `moving_onset_spread_s` (3–5 s) là độ lệch thời điểm bắt đầu chạy > 0,2 m/s. Nó gồm cả phản
  ứng của controller, không phải độ lệch START. START tự nó được xác nhận cùng `t_start` trên cả 3
  link.

**Phase 4, mạng và CPU.**
- netem chỉ áp lên traffic tới .100–.103. Profile `field` đo được: RTT ping solo1→solo2 trung bình
  11,6 ms (max 49 ms), tới gz 0,013 ms. solo1 gửi khoảng 200 gói/s DDS qua netem (27 907 gói, mất
  2 %), xác nhận DDS giữa các container đi qua UDP/eth0 (`ipc: private` chặn SHM).
- Mất gói Gilbert–Elliott tính theo gói, không theo thời gian. Burst trung bình 60 gói ≈ 0,3 s ở
  200 gói/s (mọi peer cùng mất, giống Wi-Fi của máy gửi bị rớt).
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

**Chưa có kết quả hợp lệ.** Script `tools/matrix.sh` (3 profile × CPU off/on, `--repeat N`, log đầy
đủ từng ô trong `runs/sim/matrix_<ngày>/`) đã chạy 3 lần đầy đủ:

| ma trận | bước | kết quả | lý do không dùng được |
|---|---|---|---|
| `matrix_20261213_011336` | 1 ms | ideal: 2 lần bay hết nhiệm vụ (FAILED); field/degraded: hỏng ở chuẩn bị | RTF 0,73; code bị sửa giữa chừng |
| `matrix_20261213_020250` | 2,5 ms | 12/12 hỏng ở chuẩn bị | FC ~287 Hz; lỗi `matrix.sh` (dưới) |
| `matrix_20261213_023434` | 1,5 ms | 12/12 hỏng ở chuẩn bị | lỗi `matrix.sh` (dưới) |

- **Lỗi `matrix.sh` (đã sửa):** script từng gọi `run.sh status` giữa `up` và `scenario`.
  - Với lời gọi đó, 24/24 ô hỏng ở bước chuẩn bị (link lost, G bị bỏ qua, schedule mismatch), kể cả
    với mạng ideal.
  - Kiểm tra lại ở 1,5 ms, ideal/off ×2: có lời gọi thì 2/2 hỏng, bỏ lời gọi thì 2/2 bay hết nhiệm
    vụ (2 dòng 1,5 ms cuối trong bảng Phase 3).
  - Nguyên nhân chưa rõ. `status.py` chỉ subscribe, nhưng chạy ngay sau `up`, lúc DDS discovery và
    origin còn đang diễn ra.
- Với bước 1,25 ms hiện tại, mọi ô 3 UAV là INVALID (RTF ≈ 0,89) cho tới khi chạy trên máy nhanh
  hơn. Đo netem riêng (mục trên) vẫn đúng, vì không phụ thuộc bước vật lý.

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
- Bước vật lý 1,25 ms thay vì 1 ms; 3 UAV chỉ đạt RTF 0,89 trên máy lab (xem Phase 2).
- `--gui` (Gazebo GUI + RViz) mới kiểm tra cấu hình compose, chưa mở thử cửa sổ.
- `mavlink_check` dưới Gazebo đọc tốc độ từ bridge không ổn định (−0,07/−0,02 m/s, có lần 2,75 m/s
  khi bật MPC). Chưa rõ nguyên nhân. Với `--physics sitl` thì số đọc bình thường.
- netem `field` là mô hình xấp xỉ từ một phép đo 40 s. `degraded` không lấy từ phép đo.
