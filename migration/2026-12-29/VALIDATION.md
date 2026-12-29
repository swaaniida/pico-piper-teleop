# 검증 범위

- Python AST 및 JSON 전체 파싱 통과.
- 임시 디렉터리에서 restore_sources.py로 보조 소스 61개 최초 복원 통과. 이후 추가한 ROS SRDF와 .setup_assistant도 소스에 포함.
- 같은 목적지에 재실행 시 기존 파일 덮어쓰기를 거부함.
- Tracer 및 Unity patch의 reverse --check가 현재 소스에 일치함.
- 원본 Git bundle 9개가 git bundle verify 통과.
- 대표적인 GitHub/AWS/OpenAI 토큰 및 private-key 서명 패턴 검사에서 발견 없음. 전체 비밀정보 부재를 증명하는 것은 아니며 인증 디렉터리와 원문 이력은 복사하지 않음.
- 원본 패치/URDF/XML의 공백은 정확한 재적용을 위해 유지했으므로 diff --check의 trailing whitespace 경고가 일부 존재.
- 새 Ubuntu 설치, ROS 빌드, GPU inference, 실제 카메라/CAN/PICO/로봇 동작은 이 세션에서 재현하지 않음.
- source-checksums.json은 GitHub 보존 파일의 SHA256. 외부 binary/data backup은 별도 SHA256SUMS를 사용.
