# 실제 백업 결과

2026-12-29 생성 및 읽기 검증 완료. 저장 위치: `/mnt/windows/ubuntu-migration-2026-12-29/` (Ubuntu `/dev/nvme0n1p7`과 다른 Windows `/dev/nvme0n1p3` 파티션).

| 항목 | 크기 | 검증 |
|---|---:|---|
| workspace-data.tar | 7,768,432,640 bytes | SHA256 계산, tar 107,477개 항목 순회 통과 |
| personal-files.tar | 999,516,160 bytes | SHA256 계산, tar 1,001개 항목 순회 통과 |
| Git bundle 9개 | 약 416 MB | git bundle verify 통과, 외부 파일 SHA256 계산 |

GitHub에는 source/복원 문서만 올리고 위 데이터는 공개하지 않았다. SHA256은 backup-SHA256SUMS에 있으며 원본 외부 폴더에도 SHA256SUMS, verification.json 및 tar.contents.txt가 있다. tar 목록 순회는 모든 원본과의 byte-for-byte 비교나 실제 새 PC 설치 검증은 아니다.

외부 USB episode는 현재 마운트되어 있지 않으므로 보존 여부를 확인하지 못했다. `/home/swaaniida/piper_tracer/.runtime`의 약 13GB Unity/Android 다운로드 캐시는 제외했다. XR 서비스 설치본과 Unity 변경 소스는 보존했다. 인증정보/SSH 키/브라우저 세션/Codex 원문 이력은 제외했고 재로그인이 필요하다. 이 드라이브는 같은 물리 NVMe일 수 있으므로 디스크 전체 포맷/고장에는 보호되지 않는다.

복원 시작: RESTORE.md. 기존 소스 이력은 `git clone piper_tracer.bundle`로 복구할 수 있다. dirty Unity/Tracer 변경은 별도 patches 적용, custom ROS 소스/mesh는 workspace-data.tar 또는 Git 보조 소스로 복원한다. 외부 tar는 인증 디렉터리를 포함하지 않지만 개인 문서/업무 데이터가 있으므로 공개 업로드하지 않는다.
