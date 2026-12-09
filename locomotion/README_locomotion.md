# Locomotion (Biped 12관절) — MuJoCo sim2sim

이 폴더는 보행 정책을 **시뮬레이션으로만** 확인하는 코드다. 여기 있는 어떤 스크립트도 CAN 이나 모터에 접근하지 않는다.

## 구성

| 경로 | 내용 |
|---|---|
| `policy/biped_20260328/` | 학습 PC 에서 가져온 정책 (Isaac Lab v2.1.0, rsl-rl-lib 2.3.1, `Velocity-Berkeley-Humanoid-Lite-Biped-v0`, run `2026-03-28_16-10-57`, `model_5999.pt`) |
| `sim_fixed_cmd.py` | 업스트림 `scripts/sim2sim/play_mujoco.py` 를 numpy 로 옮긴 래퍼. 게임패드 대신 고정 속도 명령 |
| `inspect_policy.py` | yaml 요약 + onnx 입출력 shape 출력 |
| `real/` | 실기 도구와 실행기 (`real/JETSON.md` 참고) |
| `docs/` | 작업 지시문 |
| `media/` | 렌더링 영상 (git 제외) |

## 준비 (한 번만)

```bash
python3 -m venv ~/venvs/bhl_loco
~/venvs/bhl_loco/bin/pip install mujoco onnxruntime numpy pyyaml imageio imageio-ffmpeg
# MJCF 는 업스트림 assets 서브모듈에 있다
git clone https://github.com/HybridRobotics/Berkeley-Humanoid-Lite.git ~/code_workspace/bhl_upstream
cd ~/code_workspace/bhl_upstream
git config submodule.source/berkeley_humanoid_lite_assets.url https://github.com/HybridRobotics/Berkeley-Humanoid-Lite-Assets.git
git config submodule.source/berkeley_humanoid_lite_lowlevel.url https://github.com/HybridRobotics/Berkeley-Humanoid-Lite-Lowlevel.git
git submodule update --init
```

torch, Isaac Sim/Lab, omegaconf, 게임패드 라이브러리는 필요 없다.

## 실행 (Lowlevel 폴더에서)

```bash
PY="env PYTHONPATH= $HOME/venvs/bhl_loco/bin/python"
CFG=locomotion/policy/biped_20260328/policy_latest.yaml

# 정책 점검
$PY locomotion/inspect_policy.py $CFG

# 화면으로 보기: vx 0.3 으로 15초 걷고 5초 정지
$PY locomotion/sim_fixed_cmd.py --config $CFG --vx 0.3

# 화면 없이 영상만 저장
MUJOCO_GL=egl $PY locomotion/sim_fixed_cmd.py --config $CFG --headless \
    --vx 0.3 --walk-sec 15 --stand-sec 5 --video locomotion/media/biped_20260328_vx0.3.mp4

# 정지 명령만 (서 있는지 확인)
MUJOCO_GL=egl $PY locomotion/sim_fixed_cmd.py --config $CFG --headless --vx 0 --walk-sec 0 --stand-sec 15
```

인자: `--vx --vy --wz` (기본 0.3, 0, 0), `--walk-sec` 동안 명령 → 이후 `--stand-sec` 동안 (0,0,0). `--log x.csv` 로 매 스텝 기록.
`PYTHONPATH=` 는 ROS 경로가 섞이지 않게 하려는 것이다.

## 업스트림과 다른 점

- 업스트림 `play_mujoco.py` 는 torch·omegaconf·`inputs`(게임패드)가 필요하고, MJCF 경로(`data/mjcf/`)가 현재 assets 구조(`data/robots/berkeley_humanoid/berkeley_humanoid_lite/mjcf/`)와 맞지 않는다. 또 MJCF 가 `assets/merged/*.stl` 을 찾지만 메시는 `meshes/` 에 있다. 래퍼는 업스트림 파일을 고치지 않고 메모리에서 경로만 바꿔 로드한다.
- 관측/행동 계산은 업스트림과 같다: 관측 45 = 명령 3 + 각속도 3 + projected gravity 3 + (관절위치 − 기본자세) 12 + 관절속도 12 + 직전 action 12. 행동 = clip(action) × 0.25 + 기본자세. PD(kp 20, kd 2) 토크를 effort limit 으로 자르고 2 kHz 물리로 80 substep.
- 업스트림은 게임패드 vy 를 0.5 배 하지만 래퍼는 준 값을 그대로 쓴다.

## 결과

우리 정책(2026-03-28 run) 파일은 아직 이 저장소에 없다. 아래는 업스트림 `checkpoints/policy_biped_25hz_a.onnx` 로 래퍼를 검증한 결과다.

- vx 0.3: 15초 동안 3.9 m 전진(평균 0.26 m/s), 넘어짐 없음. 오른쪽으로 조금씩 휨(y −1.2 m).
- 정지 명령(0,0,0): 15초 서 있음, 밀림 7 cm.
- vx 0.25 이하: **걷지 않고 서 있다** (정책의 명령 문턱). 공중에 매단 상태에서는 vx 0.45 이상이어야 다리를 흔든다.

## 실기 실행기

실기용 도구(버스·IMU 확인, 캘리브레이션, 부호표, 실행기)는 `real/` 에 있다. 순서와 명령은 `real/JETSON.md`.

## 실기 코드 요약 (읽기만 함, 실행하지 않음)

실기 코드는 Python 경로(`scripts/run_locomotion.py` + `robot/humanoid.py`)와 C 경로(`csrc/real_humanoid.cpp` + 별도 정책 프로세스, UDP)가 있다. 우리 Lowlevel 의 이 파일들은 업스트림과 동일하다.

- **관측 순서**: 저수준 상태 35개 = IMU 쿼터니언(w,x,y,z) 4 + IMU 각속도 3 + 관절위치 12 + 관절속도 12 + 모드 1 + 명령 3 → `RlController.update` 가 45개 정책 관측(명령, 각속도, projected gravity, 관절위치−기본자세, 관절속도, 직전 action)으로 바꾼다.
  - Python: IMU = HiWonder IM10A, `/dev/ttyUSB0`, 460800 baud, deg/s → rad/s 변환. 명령 = 게임패드(`inputs`) 왼스틱 Y=vx, 오른스틱 X=vy, 왼스틱 X=yaw.
  - C: IMU = BNO085 + Arduino(`imu/bno085_arduino`), `/dev/serial/by-path/pci-0000:00:14.0-usb-0:4:1.0`, 1 Mbaud, float 패킷(동기 0x75 0x65), 축 변환은 펌웨어에서. 명령 = UDP 10011 (13바이트: 모드 u8 + vx,vy,yaw float).
- **관절 매핑** (정책 순서 = 로봇 순서): 0 L hip_roll(ID1) 1 L hip_yaw(3) 2 L hip_pitch(5) 3 L knee(7) 4 L ankle_pitch(11) 5 L ankle_roll(13), 6 R hip_roll(2) 7 R hip_yaw(4) 8 R hip_pitch(6) 9 R knee(8) 10 R ankle_pitch(12) 11 R ankle_roll(14).
  - 방향 부호 `[-1,1,-1,-1,-1,1, -1,1,1,1,1,1]`. 모터값 = (목표 + offset) × 부호, 측정값 = 모터값 × 부호 − offset.
  - 오프셋: 작업 폴더의 `calibration.yaml` (`position_offsets: [12개]`). `scripts/calibrate_joints.py` 가 각 관절을 기구 한계까지 손으로 밀어 만든다(전원 켤 때마다).
  - **버스 이름이 하드코딩**: Python·C 모두 왼다리 `can0`, 오른다리 `can1`. 공식 문서(왼다리 CAN2, 오른다리 CAN3)와 다르다.
- **모터로 보내는 값**: 시작 시 kp/kd/torque limit 을 모터 파라미터로 쓰고(Python: 20/2/**4 Nm** 고정, C: yaml 의 kp/kd/effort), 이후 PDO2 프레임(위치 목표 float + 속도 목표 0)만 보낸다. PD 는 모터 펌웨어가 돈다. 주기: Python 25 Hz(정책 주기에 맞춰 한 번), C 250 Hz(정책은 25 Hz 로 UDP 수신).
- **상태 전이**: IDLE(현재 위치 유지, 실제로는 DAMPING) → RL_INIT(POSITION 모드, 기본자세로 선형 보간: Python 100스텝=4초, C 200스텝=0.8초) → RL_RUNNING(정책) → IDLE(DAMPING). 전환: 게임패드 A+LB=초기화, A+RB=정책 실행, X 또는 스틱 클릭=정지. C 는 키보드 r/t/q 도 된다. Ctrl+C 1회 = 전 관절 DAMPING, 2회 = IDLE.
- **팔 코드와 프로토콜**: `vr_control_watchdog_biarm.py` 도 같은 `recoil` 라이브러리(업스트림과 동일 파일)로 같은 모드 값, 같은 파라미터 쓰기, 같은 PDO2(`write_read_pdo_2`)를 쓴다 → 같은 펌웨어 프로토콜. 차이: 팔 코드는 팔을 can0/can1 에 두고, 오프셋을 모터 파라미터(`POSITION_CONTROLLER_POSITION_OFFSET`)로도 다룬다.
