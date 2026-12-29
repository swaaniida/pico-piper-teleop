# 디스크 포맷 전에 추가 보존한 작업 자료

`robot-results.tar.gz`에는 teleop episode의 JSON 메타데이터와 수집 계획, grasp의 RGB-D 캡처와 결과 JSON, 로봇 상태 스냅샷 등 총 146개 파일이 있습니다. `piper_tracer.bundle`과 `tracer_ros2.bundle`에는 Git 커밋 이력이 있습니다. 두 bundle은 작업 트리의 미커밋 변경을 포함하지 않으므로 필요한 패치는 복구 안내를 따라 적용합니다.

```bash
cat robot-results.tar.gz.part-{00,01,02} > robot-results.tar.gz
sha256sum -c SHA256SUMS
tar -tf robot-results.tar.gz
```

영상과 프레임 전체, teleop JSONL 로그, XR 설치본, 원본 모델 mesh, 개인 문서는 이 디렉터리에 포함되어 있지 않습니다. 전체 백업의 구성과 복원 순서는 [복구 안내](../../migration/2026-12-29/RESTORE.md)에 있습니다. 보존된 grasp 궤적은 과거 실험 결과이며 새 환경의 실기 실행에는 재계산과 검증이 필요합니다.
