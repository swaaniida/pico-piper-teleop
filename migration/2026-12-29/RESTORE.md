# Ubuntu 이관 기록 — 2026-12-29

이 디렉터리는 삭제 예정 Ubuntu 22.04.5 / Python 3.10 / ROS2 Humble 환경의 실제 상태를 기록한다. 원본 teleop HEAD는 `f643487ecb82b2a08c55f5693b977e6a4f6803a1`. 재설치 검증은 문법·오프라인 무결성 수준이며 새 PC와 실물 로봇에서의 성공을 뜻하지 않는다.

## 먼저 보존할 것

Windows 드라이브 `ubuntu-migration-2026-12-29/`에 workspace-data.tar와 personal-files.tar를 작성한다. workspace-data에는 수집 episode(약 6.7GB), grasp captures/이전 스크립트, MuJoCo 원본 모델, ROS 소스/mesh, 로컬 보정값, `/opt/apps/roboticsservice`가 들어간다. 개인 문서/Zotero/다운로드는 personal-files에만 있다. `BACKUP-STATUS.md`의 실제 검증 결과와 SHA256SUMS를 확인한다. 이 Windows 파티션까지 포맷하면 백업도 없어지므로 다른 물리 디스크에도 복사해야 한다. 외부 USB episode는 현재 마운트되어 있지 않아 복사/검증하지 못했다.

GitHub만으로 대용량 영상·서비스 binary·원본 모델 mesh·개인 문서는 복원되지 않는다. 인증키, 비밀번호, SSH private key, 브라우저 로그인, Codex 인증/대화 원문은 공개 저장소에 넣지 않았다. GitHub, SSH/원격 inference, Tailscale, Unity/PICO 계정은 새 기기에서 다시 인증한다.

## 복원 순서

1. Ubuntu 22.04와 ROS2 Humble, Miniconda를 설치한다. `inventory/`는 실제 설치 목록이고 패키지 저장소 가용성은 별도 확인이 필요하다. 모든 dpkg 항목을 무작정 설치하지 않는다.
2. 이 브랜치를 recursive clone하고 README와 docs/PICO_CAMERA_VIEW.md, docs/INFERENCE_ROLLOUT.md를 읽는다. 원래 폴더명은 `~/piper_tracer`이며 기존 코드에는 사용자 절대 경로가 남아 있으므로 이를 유지하거나 검색 후 수정한다.
3. Windows 백업의 SHA256SUMS를 `sha256sum -c SHA256SUMS`로 확인한다. `tar -tf workspace-data.tar`로 내용을 검사한다. 빈 임시 디렉터리에 해제하고 필요한 항목을 옮긴다. `/opt/apps/roboticsservice`는 관리자 권한으로 별도 복원한다. 전체 tar를 `/`에 그대로 풀지 않는다.
4. `python3 migration/2026-12-29/restore_sources.py --destination "$HOME"`로 Git에 보존한 보조 소스를 복원한다. 기존 파일은 덮어쓰지 않는다. `__RESTORE_HOME__`는 목적지 경로로 치환된다. 원격 inference의 `GRASPGEN_HOST`, `/path/to/graspgenx-realsense`는 실제 서버로 바꾼다.
5. repositories.json의 upstream과 커밋을 맞춘다. patches/는 해당 repo의 기록된 HEAD에만 `git apply --check` 후 적용한다. teleop 내 기존 tracer patch와 같은 변경을 중복 적용하지 않는다. Unity의 새 LocalViewBuilder는 기존 deployment/pico-local-view에 보존되어 있다.
6. conda `piper-xr` Python 3.10 생성 후 teleop 루트에서 `./install.sh`. environments/*-versions.txt는 실제 관측 버전이며 torch/CUDA/ROS 바이너리까지 다른 OS에 호환되는 lockfile은 아니다. grasp/MuJoCo/lerobot는 별도 venv를 만들고 버전을 참고한다. ROS 패키지는 시스템 Python과 Humble을 사용한다.
7. `~/tracer_ros2_ws`와 `~/piper_ros2_ws`를 `colcon build --symlink-install`로 새로 빌드한다. ROS 환경을 source하고 소스 의존성을 rosdep으로 확인한다. build/install은 옮기지 않는다. grasp는 자체 piper_umi_description 및 piper_umi_moveit_config와 MoveIt 서비스가 필요하다.
8. CAN link 규칙을 설치하고 serial/새 USB 장치를 대조한다. PiPER 1Mbps, Tracer 500kbps. 카메라는 동일 serial SN0001이므로 USB by-path 포트를 새 환경에서 다시 매핑한다. PICO Send 대상 IP도 다시 지정한다.
9. 소프트웨어 preflight → camera/XR 입력 → dry-run → shadow → 작업 반경 확인 후 작은 범위의 live 순서로 진행한다. 이관 스크립트는 로봇을 움직이거나 서비스를 시작하지 않는다.

## 작업별 진입점

| 작업 | 소스/진입점 | 필요한 외부 항목 |
|---|---|---|
| PICO + PiPER + Tracer 수집 | 저장소 README, ./setup, ./start | XR 서비스, PICO, CAN 2개, 카메라 2개, episode USB |
| ACT 세 모델 shadow 비교 | docs/INFERENCE_ROLLOUT.md, ./rollout-fetch-all, ./rollout-compare | manifest의 GitHub Release checkpoint, 카메라/상태 |
| D435i grasp | workspaces/piper_grasp/scripts/one_click_grasp.py | D435i, MoveIt, TF/URDF, 원격 GraspGen-X |
| As2+PiPER MuJoCo | workspaces/MuJoCo/README.md | 백업의 models/mesh, Python 의존성, PICO 사용 시 XR 서비스 |

## 반복하면 안 되는 문제

- 미추적 디렉터리와 ignored config도 실제 작업이다. 기존 .gitignore는 scripts/config/data를 제외하여 grasp와 로컬 상태가 Git에 없었다. 새 파일은 `git status --ignored`, 별도 manifest로 점검한다.
- 로컬에는 원격 main보다 앞선 커밋 4개가 있었다. 이관 브랜치에는 기존 HEAD의 전체 파일 상태를 포함하고, 원본 커밋 이력은 외부 백업의 Git bundle에 보존했다. Git CLI에 GitHub 인증이 없어 연결된 GitHub 도구로 게시하므로 게시 커밋 SHA는 원본과 달라질 수 있다. 작업 종료 시 push 후 원격 SHA를 대조한다.
- CAN ERROR-PASSIVE는 해당 CAN down/up 후 ERROR-ACTIVE/피드백을 확인한다. 피드백이 없으면 새 목표 전송/추정 복귀/토크 해제를 하지 않는다. ResetPiper, firmware/zero/limit/offset 변경을 복구 수단으로 쓰지 않는다.
- grasp의 pose_bridge는 piper_base_link / piper_umi_nominal_tcp / D435 optical frame을 사용한다. TCP +Z 177mm→150mm 변경 도구가 있지만 적용 완료를 가정하지 않는다. URDF와 실제 TCP/카메라 외부보정을 확인하고 변경 전 IK/trajectory는 폐기 후 재계산한다. snapshot config에 verified_on_real_robot=false도 존재한다.
- grasp 실기 실행·torque-off 스크립트에는 과거 확인 절차를 바꾼 이력이 있다. 보존은 안전성 인증이 아니다. 이전 trajectory, initial/park pose를 새 하드웨어에 바로 실행하지 않는다.
- 로컬 calibration의 Tracer route/start pose는 이전 공간 전용이며 새 환경에서는 다시 teach한다. 보정 JSON은 참고/복구용으로만 보존했다.
- USB 미마운트/쓰기불가/공간 부족 때 내부 디스크 대체를 허용하지 않는다. episode writer queue drain/fsync와 validation valid=true를 확인한다. 원본 영상은 overlay 없는 것을 유지한다.
- 모델 checkpoint의 이름/step/checksum을 manifest로 확인한다. batch64는 50k이며 200k와 혼동하지 않는다. shadow 검증은 live 제어 승인과 다르다.
- MuJoCo body 제어는 Unitree PPO 정책이 아니다. 호환 학습 checkpoint가 없으므로 실물 As2 보행으로 해석하지 않는다. 모델 출처/커밋은 MuJoCo README에 있고 mesh는 비공개 로컬 백업으로 보존했다.
- OS 업데이트/다른 GPU의 CUDA/USB passthrough/네트워크 주소/절대 경로는 목록만 복사해서 해결되지 않는다. 새 기기에서 각 계층을 독립 검증한다.

## 다음 환경 삭제 전 완료 기준

변경 소스 push 및 원격 SHA 확인 → 외부 백업 생성 → SHA256 및 tar 목록 확인 → 별도 디렉터리 clone/복원 리허설 → camera/XR/CAN/모델 접근 확인 → 데이터가 다른 디스크에 있음을 확인한다. Git 저장소만 보고 삭제 완료를 판단하지 않는다. 원인 불명의 실기 장애를 이 문서만으로 해결했다고 주장하지 않는다.
