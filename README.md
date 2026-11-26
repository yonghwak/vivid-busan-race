# VIVID BUSAN 2026 자율운항선박 레이스 주행 코드

부산대 팀 - 2026 대학생 자율운항선박 경진대회 (부산 북항) 용.
회피 엔진은 KABOAT 올인원(`kaboat_all_in_one.py`) 미션5를 그대로 쓰고, 주행 로직만 새로 얹은 것.

## 구성
| 파일 | 역할 |
|---|---|
| `race/race_run.py` | 레이스 주행 노드 (출발 대기, 구간 진행, 가속, 접촉 탈출 가드, 조심 모드, 추월/따라가기, 가로지르는 배) |
| `race/tactics.py` | 라이다 물체 추적 - 부표(정지)와 상대 배(움직임) 구분 |
| `race/sim_core.py` / `sim_server.py` / `sim_view.html` | 맥 시뮬 (http://localhost:8765) |
| `race/test_race_run.py` | 테스트 |
| `race/review/` | 주행 사후 분석 도구 |
| `reference/allinone_final.py` | 올인원 원본 사본 (테스트·시뮬용. 젯슨에서는 `~/kaboat_all_in_one.py` 를 씀) |
| `reference/CLAUDE.md` | 배·코드 배경 문서 |

## 젯슨에서 실행
```bash
# 장비 노드 + thruster_output 은 따로 켠다. 올인원은 켜지 말 것 (/cmd_final 충돌)
python3 race/race_run.py --ros-args -p scan_min_range:=0.45
# 출발 신호에 맞춰 엔터. 그 전에는 출력 0
```
좌표는 `field_config.py` 의 `RACE_WAYPOINTS` 또는 `--wp "위도,경도;위도,경도"`.
반드시 터미널에서 직접 실행 (엔터 입력을 받아야 출발함).

## 맥에서 시뮬 / 테스트
```bash
cd race && python3 sim_server.py --port 8765
cd race && python3 -m unittest test_race_run.py
```
