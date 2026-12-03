# N3-09A: Tái dựng cảnh nuScenes trong CARLA

> Khối: Tạo và tìm dữ liệu · Chủ đề gốc: 09 · Real2Sim · Dữ liệu: nuScenes + CARLA · Mức độ: Nâng cao

## Tổng quan

Đọc cuboid và ego-pose của cảnh nuScenes đã gán nhãn, đặt xe và người tương ứng trong CARLA, rồi đổi thời tiết và góc camera để render các biến thể kèm nhãn.

Nhãn lấy từ simulator nên không cần gán tay lại: một cảnh đã gán nhãn sinh ra nhiều ảnh mới có nhãn.

```
nuScenes (cuboid + ego-pose)
   → converter (đổi hệ tọa độ)
   → replay trong CARLA (đặt actor đúng pose)
   → camera rig + weather/camera sweep
   → ảnh + nhãn (3D box, 2D box, mask, visibility)
   → QA + đo baseline vs pilot
```

## Chỉ số đo (baseline → pilot)

1. **Sai số vị trí vật thể sau tái dựng** (center error, yaw error, BEV IoU, 2D IoU).
2. **Số biến thể có nhãn mỗi cảnh** (chỉ tính biến thể vượt QA).

Baseline và pilot là **hai lần chạy cùng một code**, khác nhau ở các cờ trong `config.yaml`. Hai lần chạy được so sánh ở Phase 5.

## Nguyên tắc

- Mỗi phase chỉ được sang phase sau khi qua kiểm tra của chính nó, vì lỗi ở Phase 1 sẽ lan xuống mọi phase sau.
- Vai trò: **AI engineer** phụ trách Phase 0–4; **Data annotator** phụ trách label spec (viết sớm, song song) và QA ở Phase 5.

## Cấu trúc repo

```
n3-09a/
├─ config.yaml        # cờ baseline/pilot, seed, đường dẫn
├─ convert.py         # Phase 1
├─ replay.py          # Phase 2
├─ rig.py             # Phase 3
├─ variants.yaml      # Phase 4
├─ export.py          # Phase 4
├─ evaluate.py        # Phase 2, 3, 5
├─ tests/
└─ docs/label_spec.md # annotator
```

## Yêu cầu và cài đặt

- Máy có GPU rời (kiểm tra bằng `nvidia-smi`), CARLA 0.9.16, nuScenes v1.0-mini (cần tài khoản nuscenes.org).

```bash
# Chạy server CARLA
./CarlaUE4.sh -quality-level=Low

# Thư viện Python
pip install carla==0.9.16 nuscenes-devkit pyquaternion numpy opencv-python
```

```python
from nuscenes.nuscenes import NuScenes
nusc = NuScenes(version='v1.0-mini', dataroot='data/nuscenes')
```

Smoke test: spawn 1 xe + camera RGB trong CARLA và lưu 1 ảnh.

---

## Các phase

### Phase 0: Setup

- **Input:** máy có GPU rời, gói CARLA 0.9.16, nuScenes v1.0-mini, tài khoản nuscenes.org
- **Logic:**
  1. Chạy server CARLA
  2. Cài thư viện Python
  3. Load `NuScenes(version='v1.0-mini', dataroot=...)`
  4. Spawn 1 xe + camera RGB, lưu 1 ảnh
- **Output:** `test.png` từ CARLA, dataset load không lỗi, `requirements.txt` chốt phiên bản
- **Pass khi:** cả hai smoke test chạy được
- **Rủi ro:** thiếu GPU hoặc VRAM. Nếu vậy, báo sớm để chuyển sang máy khác.

### Phase 1: Converter

- **Input:** `sample_annotation` (translation, rotation, size, category, instance_token), `ego_pose` của frame đầu, bảng ánh xạ category → blueprint
- **Logic:**
  1. global → ego0: `p = q0⁻¹·(p_global − t0)`, `q = q0⁻¹·q_box`
  2. nuScenes → CARLA: `y → −y`, `yaw → −yaw`
  3. tâm box → origin actor: trừ `R(yaw)·bbox.location`
  4. chọn blueprint có `extent` gần `size` nhất (cờ `match_size`)
  5. category không có blueprint thì bỏ và ghi log
- **Output:** `convert_scene(scene) → {instance_token: [(t, pos, quat, size, category, blueprint)]}`, danh sách vật thể bị bỏ, bộ unit test
- **Test bắt buộc:**
  - Round-trip 1000 box ngẫu nhiên, sai số ≤ 1e-6
  - Vật bên trái ego ⇒ `y_carla < 0`
  - nuScenes quay trái 90° ⇒ `yaw = −90°` trong CARLA
  - Xe có `bbox.location.x ≠ 0` vẫn cho tâm đúng sau khi spawn
- **Pass khi:** toàn bộ test pass

### Phase 2: Replay 1 scene

- **Input:** output Phase 1, chuỗi `ego_pose` của scene, 1 spawn point làm anchor (Mức A), config (seed, 20 Hz)
- **Logic:**
  1. Bật synchronous mode, `fixed_delta_seconds = 0.05`
  2. Nội suy mỗi instance giữa 2 keyframe liên tiếp (lerp vị trí, SLERP quaternion), không extrapolate (cờ `interpolate`)
  3. Mỗi tick: spawn khi bắt đầu tồn tại, `set_transform`, `destroy` khi hết. Tắt physics cho actor replay.
  4. Tại tick trùng keyframe: đọc lại transform, đổi ngược sang frame nuScenes, so với GT
- **Output:** video 20 giây, `replay_errors.csv` (center error, yaw error theo instance và keyframe), mean / median / p95
- **Pass khi:** xe chạy mượt đúng quỹ đạo, sai số nhỏ
- **Lưu ý:** sai số ở bước này chủ yếu chứng minh converter không có bug, không chứng minh cảnh giống thật. Báo cáo cần nói rõ điều này và bổ sung BEV IoU để phản ánh lệch kích thước.

### Phase 3: Camera rig

- **Input:** `calibrated_sensor` của 6 camera (translation, rotation, intrinsic), actor ego, output Phase 2, GT 3D box
- **Logic:**
  1. FOV ngang: `2·atan(W/(2·fx))`, ảnh 1600×900
  2. Pose camera: `R_carla = S @ R_cam @ B` với `B = [[0,1,0],[0,0,-1],[1,0,0]]`, `S = diag(1,−1,1)`. **Công thức suy ra bằng tay, cần kiểm chứng ở bước 3.**
  3. Test cột mốc: đặt vật ở điểm biết trước, so pixel thực tế với pixel tính từ intrinsic
  4. Gắn RGB + instance segmentation + depth tại mỗi pose
  5. So 2D IoU: 2D box từ mask CARLA so với 2D box project từ GT bằng devkit (chỉ xét vật có visibility cao, không bị cắt khung). Thêm phép so thứ hai: project 3D bbox của actor CARLA, để tách lỗi calibration khỏi lỗi render.
- **Output:** ảnh RGB / instance / depth × 6 camera × mỗi frame, `iou_report.csv` (theo vật thể, camera, category), kết quả test cột mốc
- **Pass khi:** test cột mốc đạt, median 2D IoU đủ cao. Ngưỡng đặt sau khi đo 2–3 scene.

### Phase 4: Variants + labels

- **Input:** pipeline Phase 2–3, `variants.yaml` (weather params, offset camera, seed), label spec của annotator
- **Logic:**
  1. Với mỗi biến thể: đặt `WeatherParameters` (preset hoặc tự chỉnh), đổi pose camera (yaw ±10–15°, pitch, độ cao, FOV), replay lại. Replay deterministic nên GT không đổi.
  2. Sinh nhãn mỗi frame: `instance_token`, category, 3D box, 2D box, mask RLE, visibility (lấy mẫu lưới điểm trong box, project, so với depth buffer)
  3. Lọc tự động: mask rỗng, box ngoài khung, vật quá nhỏ
- **Output:** `scene_xxx/variant_yy/{images, labels.json}`, `manifest.json` (số biến thể, số nhãn trước và sau lọc)
- **Pass khi:** mỗi scene có N biến thể, nhãn đúng schema và qua lọc tự động

### Phase 5: QA + đo

- **Input:** output Phase 4 của 5–10 scene (chọn cả Boston lẫn Singapore), `config_baseline` và `config_pilot`, label spec
- **Logic:**
  1. Chạy cả hai config trên cùng scene
  2. QA: lấy mẫu 5–10% frame (phân tầng theo weather và camera), review theo checklist (box lệch, thiếu vật, sai class, lơ lửng, xuyên nhau). Người thứ hai review 20% mẫu để tính độ đồng thuận.
  3. Tổng hợp số liệu từ Phase 2–4
- **Output:** bảng baseline vs pilot, báo cáo QA, mục giới hạn, video minh họa

| Chỉ số | Baseline | Pilot |
|---|---|---|
| Center error (median / p95) | đo | đo |
| Yaw error | đo | đo |
| BEV IoU | đo | đo |
| 2D IoU (median) | đo | đo |
| Số biến thể có nhãn/cảnh | 1 | đo |
| QA pass rate | không áp dụng | đo |
| % vật bị bỏ | đo | đo |

Các ô "đo" phải lấy từ lần chạy thật, không điền số ước đoán.

## Mức mở rộng (chỉ khi pilot xong)

- **Mức B:** dựng OpenDRIVE từ map expansion của nuScenes để có đường đúng hơn
- **Mức C:** NuRec hoặc Cosmos Transfer. Cần CUDA 12.8+ và Ubuntu 22.04, nặng và lệch khỏi trọng tâm đề.

## Giới hạn

- Domain gap thị giác: ảnh CARLA không giống ảnh quay thật
- Map CARLA khác thực tế (Mức A chỉ neo theo ego-frame)
- Pedestrian không có animation khi replay bằng `set_transform`
- Category không có blueprint tương ứng bị bỏ
- Sai số vị trí ở Phase 2 chủ yếu kiểm tra converter, không chứng minh cảnh giống thật
- Điều khoản license nuScenes (thường giới hạn phi thương mại): đọc kỹ trước khi công bố dữ liệu phái sinh

## Tài liệu tham khảo

- nuScenes: https://www.nuscenes.org
- CARLA: https://carla.org