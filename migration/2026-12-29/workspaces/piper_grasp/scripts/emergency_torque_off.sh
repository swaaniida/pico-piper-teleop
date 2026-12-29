#!/usr/bin/env bash
set -euo pipefail

BASE="$HOME/piper_grasp"
SAFETY_DIR="$BASE/safety"
mkdir -p "$SAFETY_DIR"

# 이후 실제 로봇 실행 프로그램이 확인할 정지 요청
touch "$SAFETY_DIR/STOP_REQUESTED"

echo "[SAFETY] STOP 요청 기록"
echo "[SAFETY] PiPER 모터 비활성화 명령 실행"

timeout 10s \
  "$BASE/.venv/bin/python" \
  "$BASE/scripts/torque_off.py"

echo "[SAFETY] Torque-off 명령 종료"
