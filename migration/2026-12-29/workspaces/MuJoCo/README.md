# Unitree As2 + AgileX Piper (MuJoCo)

Unitree **As2** 위에 AgileX **Piper**를 고정 장착한 MuJoCo 모델입니다. Piper의 base는 As2의 `base_link`에 속한 `piper_mount` body에 연결되어 함께 움직입니다.

## 실행

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python build_model.py
.venv/bin/python simulate.py
```

뷰어의 `Control` 패널에서 `piper_joint1`~`piper_joint6`, `piper_gripper`를 조절할 수 있습니다. `simulate.py`는 As2 다리에 간단한 PD 자세 유지 토크를 걸며, `--no-leg-hold`로 끌 수 있습니다.

바닥 작업용 낮은 앉은 자세로 시작하려면 다음을 실행합니다.

```bash
.venv/bin/python simulate.py --sit
```

서 있는 상태에서 자연스럽게 전방으로 기울여 그리퍼를 바닥에 댄 자세:

```bash
.venv/bin/python simulate.py --forward-floor
```

## 마운트 위치 조절

기본 장착점은 As2 base frame 기준 `(0, 0, 0.105) m`입니다.

```bash
.venv/bin/python build_model.py --mount-x 0.02 --mount-z 0.12
```

`models/as2_piper.xml`은 생성 결과이므로 직접 고치기보다 `build_model.py`의 옵션으로 다시 생성하는 편이 안전합니다.

## PICO teleoperation

실제 PICO 입력을 MuJoCo Piper의 6D IK와 As2의 kinematic 평면 이동에 연결합니다.
CAN, ROS, `piper_sdk`, Tracer bridge는 사용하지 않습니다. XRoboToolkit service가
`127.0.0.1:60061`에서 실행 중이어야 합니다.

```bash
.venv/bin/python pico_mujoco_teleop.py
```

PICO 없이 simulator-only scripted 입력을 검증할 수 있습니다.

```bash
.venv/bin/python pico_mujoco_teleop.py --no-pico
.venv/bin/python pico_mujoco_teleop.py --sit --no-pico
.venv/bin/python pico_mujoco_teleop.py --forward-floor --no-pico
```

- 오른쪽 grip: arm clutch
- 오른쪽 trigger: gripper (`--reverse-gripper`로 방향 반전)
- A: Piper arm을 선택된 초기 자세로 2초간 부드럽게 복귀 (base 정지)
- 왼쪽 grip + 왼쪽 stick Y: 전후 이동
- 왼쪽 grip + 오른쪽 stick X: 회전
- B 또는 0.2초 이상 stale: arm hold, base zero

방향 보정은 `mujoco_base_bridge.py`의 `BASE_FORWARD_SIGN`과
`BASE_YAW_SIGN`만 변경합니다. 현재는 실제 보행 정책 대신 As2 free base의
x/y/yaw kinematic 이동과 속도 연동 diagonal trot을 함께 사용합니다. FL+RR과
FR+RL이 교대로 stance/swing하며, 정지 명령에서는 기본 자세로 복귀합니다.
As2 시각화 속도 범위는 최대 `0.35 m/s`, `0.70 rad/s`이며 실제 Tracer의
`0.15 m/s`, `0.40 rad/s`보다 빠르게 조정되어 있습니다.

### Body joystick layout

기존 실행 파일과 설정을 유지하면서 stick 배치만 변경한 별도 실행 파일입니다.

```bash
.venv/bin/python pico_mujoco_body_teleop.py
```

시작 시 Piper는 `[J1..J6]=[0, 45, -10, 0, -5, 0]°` 자세로 부드럽게 이동합니다. EE는 전방을 향하고 손목 J4~J6는 중립에 가까운 원래 방향을 유지해 추가 회전을 만들지 않습니다. A를 누르면 이 팔 초기 자세로 2초간 복귀하며, 복귀 중 base 이동 명령은 정지합니다. 기존 `pico_mujoco_teleop.py`의 시작 자세는 변경하지 않았습니다.

PICO 장치 없이 PICO controller 형식의 입력 샘플을 viewer에서 재생하려면:

```bash
.venv/bin/python pico_mujoco_input_test.py
```

실제 입력과 동일한 `PicoSample` 축/grip/B/stale 필드와 body-layout 매핑을 사용합니다.
왼쪽 grip이 deadman enable이고 B 또는 stale 샘플은 정지시킵니다. XRoboToolkit/PICO
연결은 필요 없으며, viewer를 닫으면 종료합니다. GUI 없이 5초만 확인하려면
`.venv/bin/python pico_mujoco_input_test.py --headless --duration 5`를 실행합니다.

PICO 없이 MuJoCo viewer에서 전후진·회전·대각선·pitch/roll 동작을 순차 검증하려면:

```bash
.venv/bin/python validate_as2_motions.py
```

각 동작을 화면에 재생하며 몸체 이동량, 높이/기울기, 접촉 발 수와 다리 토크 포화를
출력합니다. 창을 닫으면 종료합니다. GUI 없이 실행하려면 `--headless`를 붙입니다.

왼쪽 grip을 누르는 동안 다음 analog 명령을 동시에 사용할 수 있습니다.

- 오른쪽 stick 전후: linear velocity
- 오른쪽 stick 좌우: yaw velocity
- 왼쪽 stick 전후: 다리 crouch 차등에 의한 아래/위 pitch (약 `±11°`)
- 왼쪽 stick 좌우: 다리 crouch 차등에 의한 왼쪽/오른쪽 roll (약 `±11°`)

pitch/roll은 free-base pose를 직접 변경하지 않습니다. joystick 자세 목표와 몸통의
실제 roll/pitch/각속도 오차를 피드백하고, 발 접촉을 검출해 목표 몸통 wrench를
분배한 뒤 발 Jacobian으로 다리 토크에 반영합니다. 기존 차등 thigh/calf crouch와
트롯 PD는 swing 발 궤적을 담당합니다. 전진/yaw도 free-base 적분 없이 다리 토크와
발-바닥 접촉으로 발생합니다. Piper arm과 다리를 포함한 모델 질량/중력은 MuJoCo가
계산합니다. 균형 제어는 arm 초기화 보간 중부터 활성화되고, home 다리 자세에서
측정한 서기 높이 `0.31 m`를 유지합니다. `--sit`과 `--forward-floor` 포즈에서는
이 서기 균형 루프를 비활성화해 요청한 자세를 덮어쓰지 않습니다.

이 균형 루프는 MuJoCo 모델 기반 제어기이며 Unitree의 학습된 PPO 보행 정책 자체는
아닙니다. Unitree 공식 저장소에는 As2 학습/task 설정이 있지만, 바로 로드할 As2
정책 checkpoint는 포함되어 있지 않습니다. 학습된 정책을 쓰려면 같은 As2 모델,
관측 정규화 및 action 설정으로 학습된 호환 checkpoint가 별도로 필요합니다.

두 stick 모두 축별 사각 매핑이 아닌 원형 radial deadzone을 사용합니다. 따라서
360° 모든 방향에서 stick 각도와 magnitude가 유지되고, 오른쪽 stick 대각선의
linear/yaw도 곡률을 보존한 채 동시에 부드럽게 적용됩니다. 45° 전진+회전에서는
바깥쪽 다리에 최대 `sqrt(2)` stride를 허용해 전진 성분이 축소되지 않도록 합니다.
As2 다리 기구학에서 후진이 더 효율적인 특성을 보상하기 위해 전진/후진 stride와
후진 회전 결합을 동역학 측정값 기준으로 보정해 네 대각선 이동량을 맞춥니다.

## 모델 출처

- As2: [Unitree Robotics `unitree_ros`](https://github.com/unitreerobotics/unitree_ros), commit `80b96438bcbc673379b5f35e767c40611f7e0af1`
- Piper: [MuJoCo Menagerie `agilex_piper`](https://github.com/google-deepmind/mujoco_menagerie/tree/main/agilex_piper), commit `da76818e269b82289eba39808e2fb91d679d6994`

Piper 모델 라이선스는 `models/piper/LICENSE`에 포함되어 있습니다. As2 원본 저장소에는 별도 라이선스 파일이 확인되지 않았으므로 재배포 전 Unitree의 모델 사용 조건을 확인하세요.
