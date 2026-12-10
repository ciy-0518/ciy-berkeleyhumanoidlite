# 젯슨(또는 로봇 PC)에서 다리 정책 실행 준비

이 문서의 명령은 `locomotion/real/` 의 도구만 쓴다. **젯슨의 기존 `run.sh` 와 `teleop_app` 은 건드리지 않는다**(수정·실행·중지 모두 하지 않음. 그것들이 CAN 을 쓰고 있으면 먼저 사람이 정리한다).

## 1. 코드 받기

```bash
cd <저장소>/Berkeley-Humanoid-Lite-Lowlevel     # 이 저장소 위치
git fetch origin && git checkout locomotion && git pull
```

`recoil` 은 이 저장소의 `berkeley_humanoid_lite_lowlevel/recoil` 을 스크립트가 직접 import 한다(경로 자동 추가). `pip install -e .` 은 하지 않아도 된다.

## 2. 가상환경 (한 번만)

```bash
python3 -m venv ~/venvs/bhl_loco
~/venvs/bhl_loco/bin/pip install --upgrade pip
~/venvs/bhl_loco/bin/pip install numpy onnxruntime pyyaml python-can pyserial
```

- torch, omegaconf, inputs, mujoco 는 설치하지 않는다(실기 `--backend can` 에는 필요 없다).
- onnxruntime: PyPI 에 aarch64(CPU) 휠이 있다. Python 3.8(JetPack 5 / Ubuntu 20.04)에서 최신판이 안 깔리면 `pip install "onnxruntime<1.20"`.
- ROS 가 깔린 PC 에서는 실행할 때 `PYTHONPATH=` 를 앞에 붙여 ROS 경로가 섞이지 않게 한다(아래 명령에 포함).
- IMU 시리얼 권한: `groups` 에 `dialout` 이 없으면 `sudo usermod -aG dialout $USER` 후 다시 로그인.

공통 변수:

```bash
cd <저장소>/Berkeley-Humanoid-Lite-Lowlevel/locomotion/real
PY="env PYTHONPATH= $HOME/venvs/bhl_loco/bin/python"
CFG=../policy/biped_20260328/policy_latest.yaml      # 우리 정책 (시연 기본)
# 업스트림 정책으로 시험할 때 (bhl_upstream clone 이 있으면):
# CFG=~/code_workspace/bhl_upstream/configs/policy_biped_25hz_a.yaml
# POL="--policy ~/code_workspace/bhl_upstream/checkpoints/policy_biped_25hz_a.onnx"
```

## 3. CAN 올리기

**팔 어댑터는 뽑고 다리 어댑터 2개만 꽂는다.** USB 를 다시 꽂으면 이름(can0, can1 …)이 바뀔 수 있으니 매번 확인한다.

```bash
ip -br link                    # 어댑터 이름 확인. 젯슨은 보드 자체 CAN(mttcan)이 can0 일 수 있다
./can_up.sh <이름1> <이름2>     # 팔과 같은 옵션: down → type can bitrate 1000000 → up (sudo 암호를 묻는다)
CAN_DRY=1 ./can_up.sh <이름1>   # 명령만 찍어 보기
```

- 팔에서 쓰던 옵션 그대로다(bitrate 1000000 만 지정, 나머지는 드라이버 기본값: sample-point 0.750, qlen 10).
- 이 어댑터(canable gs_usb)는 `restart-ms` 를 지원하지 않는다. **BUS-OFF 가 되면 `./can_up.sh <이름>` 으로 down → up 하는 것만이 푸는 방법**이다.
- 버스가 BUS-OFF 인 채로 두면 어댑터가 마지막 프레임을 계속 다시 보내며 에러를 낸다. 점검을 멈출 때는 `sudo ip link set <이름> down` 으로 내려 둔다.

버스 이름은 어디에도 기본값이 없다. 아래 B-1 판정으로 왼/오른을 정한다.

## 4. 실기 순서 (단계마다 확인하고 다음으로)

| 단계 | 명령 | 통과 조건 |
|---|---|---|
| B-1 버스 확인 | `$PY ping_legs.py --buses <이름1> <이름2>` (팔 ping_biarm 과 같은 방식, 읽기만). 한 다리만 보려면 `--ids 1 3 5 7 11 13`, 위치는 `--read`/`--watch`, 펌웨어·전압은 `--info` | 한 버스는 "왼다리 버스, 물어본 ID 모두 응답", 다른 하나는 "오른다리 버스 …", 에러 프레임 0, 끝에 `OK → --left-bus … --right-bus …`. "팔 버스로 보임"이 나오면 중단. BUS-OFF·프로토콜 오류면 배선 점검 후 `./can_up.sh` 로 다시 올리고 반복 |
| B-2 IMU 확인 | `$PY imu_check.py --scan` → `$PY imu_check.py --port /dev/ttyUSB0 --baud 460800` | 똑바로 g≈(0,0,−1), 앞으로 숙이면 g_x>0, 왼쪽이 내려가면 g_y>0. 안 맞으면 `--remap`, 안 되면 `--fake-imu` 로 간다 |
| B-3 캘리브레이션 | `$PY calibrate_legs.py --left-bus L --right-bus R` → 각 관절을 안내된 방향 끝까지 밀고 Enter → `$PY leg_check.py --buses L R --read` | 다리를 똑바로 내렸을 때 오프셋적용 값이 모두 0 근처 |
| B-4 부호 확인 | `$PY leg_check.py --buses L R --read` 를 보며 `joint_signs.md` 대로 하나씩 손으로 | + 방향으로 움직일 때 값이 커짐. 다르면 멈추고 보고 |
| B-5 기본 자세 | 거치대에 매달아 발이 떠 있는지 확인 → `$PY run_legs.py --backend can --left-bus L --right-bus R --config $CFG $POL --fake-imu --torque-limit 3 --vx 0` → `y` → `r` | 4초 동안 쪼그린 기본 자세로 감. 이상하면 space. **여기서 멈추고 보고** |
| B-6 정책 실행 | 같은 상태에서 `t`(명령 0 으로 시작) → 우리 정책은 `0` 그대로, 이어서 `1`(0.15). 좌우 번갈림이 가장 뚜렷한 구간이다. `3`~`5` 는 번갈림이 약해진다. 업스트림 정책이면 `4`(0.5) 이상에서만 흔들고 동작이 크다(엉덩이 약 ±34°) | 다리가 번갈아 움직임. 문제 있으면 space. 영상 촬영. 괜찮으면 `--torque-limit 4` 로 다시 |

`run_legs.py` 키: `r` 기본 자세(4초) / `t` 정책 실행(r 이 끝난 뒤만) / `space`·`q` 전 관절 DAMPING / `0`–`5` 속도 0, 0.15, 0.25, 0.35, 0.5, 0.6 / `Ctrl+C` DAMPING → 2초 → IDLE → 종료.

자동 정지(DAMPING 으로 바뀌고 이유를 출력): 모터 응답 10회 연속 없음, 목표와 측정 차이 0.8 rad 초과, 실 IMU 값이 0.2초 넘게 안 바뀜.
목표는 관절 범위 안쪽 0.05 rad 로 자르고, 정책 한 스텝당 변화는 0.15 rad 로 제한한다.
매단 시연은 이 기본값으로 둔다. **바닥에 세워 걷게 할 때만** 우리 정책은 `--track-limit 2.0 --max-step 0.5` 가 필요하다(기본값이면 1초 안에 안전장치로 멈춤, 시뮬 기준).

로그: `locomotion/real/logs/run_<시각>_can.csv` (git 제외).

## 4R. 오른다리만 시연 (왼다리 고장 시, 2026-12-10)

왼다리는 24 V·CAN 모두 분리. 오른다리 어댑터는 시리얼 `0028001E4143570320383230` 만 쓴다(`can_up.sh`·`ping_legs.py` 가 시리얼을 찍어 준다).
`--legs right` 이면 오른다리 버스 하나만 열고, 왼다리 ID(1,3,5,7,11,13)로는 핑도 보내지 않는다.

```bash
ip -br link                                                   # R = 오른다리 어댑터 이름
./can_up.sh R
$PY ping_legs.py --buses R --ids 2 4 6 8 12 14                 # B-1: 시리얼 0028, 6개 응답, 에러 0
$PY calibrate_legs.py --legs right --right-bus R               # B-3: IDLE, 손으로 각 관절 안내 방향 끝까지 → Enter
$PY ping_legs.py --buses R --ids 2 4 6 8 12 14 --watch --calibration calibration.yaml   # B-3 확인·B-4 부호 (joint_signs.md 6~11행)
$PY run_legs.py --backend can --legs right --right-bus R --config $CFG --fake-imu --torque-limit 3 --vx 0 --right-source replay
#   B-5: y → r (4초 뒤 기본 자세, 여기서 멈추고 보고)   B-6: t → 0 → 1, 영상 촬영. 이상 없으면 --torque-limit 4 로 다시
#   정지: space (그래도 안 되면 멀티탭)
```

- 시연 기본은 `--right-source replay`: 양다리 정책이 매달린 상태(시뮬)에서 낸 오른다리 궤적(`right_gait_0.00.csv`, `right_gait_0.15.csv`)을 25 Hz 로 반복한다. 숫자키 `0`·`1` 이 두 궤적을 고르고, 시작은 기본 자세에서 1초 동안 부드럽게 이어진다. 시뮬에서 엉덩이 약 ±14°, 무릎 p-p 1.2 rad(뒤로 약 90°까지 접힘), 주기 0.96초로 양다리 때와 같다.
- `--right-source` 를 빼면(`policy`) 정책을 실시간으로 돌리고 왼다리 입력은 기본 자세·속도 0 으로 준다. 리듬은 규칙적이지만 엉덩이 약 ±35°, 주기 1.2초로 양다리 때보다 두 배 넘게 크게 흔든다. 거치대 간섭을 먼저 본다.

## 5. 끝낼 때

```bash
sudo ip link set <L> down; sudo ip link set <R> down
```

`calibration.yaml` 은 로봇마다 다르므로 git 에 올리지 않는다(.gitignore). 다른 PC 로 옮길 때는 파일을 직접 복사한다.
