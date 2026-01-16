# 통합 테스트 결과 (5.0 m/s)

## 테스트 정보
- **테스트명**: integrated_test_v5.0
- **속도**: 5.0 m/s
- **목표**: 3 Lap 완주
- **개선 사항**: 초기화 개선 + 경로 추종 개선

## 결과 요약
- **완주 Lap**: 1 Lap (목표: 3 Lap)
- **평균 속도**: 4.45 m/s
- **RMS Steering Rate**: 2.7905 rad/s ✅ (목표 < 3.0)
- **RMS Lateral Error**: 0.1483 m
- **Off-track 비율**: 0.00% ✅

## 발생한 오류
- REVERSE_DRIVING (코드: 2001)
- OFFTRACK_IMMEDIATE (코드: 3001)
- TRACK_BOUNDARY_VIOLATION (코드: 1001)

## 분석
- 조향 제약 강화가 효과적 (RMS Steering Rate < 3.0)
- Off-track 비율 0.00% 유지
- 여전히 1 Lap만 완주 (오류 발생으로 중단)

## 다음 단계
속도 확장 테스트 진행 (6.0 → 10.0 m/s)
