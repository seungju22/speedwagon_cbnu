# 성주 / 최종 판 설정·도구 (12/17)

최종 시연 판을 돌릴 때 저장소 밖(`~/sj/`)에 두던 파일들. 코드 본체는 [`찬일2/v5/control/safety_supervisor.py`](../../찬일2/v5/control/safety_supervisor.py).

## 파일

| 파일 | 하는 일 |
|---|---|
| `config/sj_veh_cw_st.override.yaml` | 도커 compose 덮어쓰기. 스프린터 차량 설정 + 횡단보도·차선 변경 설정([v3_1216/config](../v3_1216/config)) + **behavior_planning 단일 스레드** |
| `config/sj_lane_driving_st.launch.xml` | Autoware `lane_driving.launch.xml`에서 behavior_planning 컨테이너만 `component_container`(단일 스레드)로 바꾼 것. 새 경로를 받을 때 컨테이너가 꺼지는 경합을 줄임 |
| `tools/cam_yolo.py` | 셔틀 앞 카메라 + YOLOv8 창. 검출을 UDP로 안전 감시에 보냄(맞은편 차로 확인, 카메라 보행자) |

## 설치

```bash
mkdir -p ~/sj
cp 성주/v4_final/config/* ~/sj/
cp 성주/v3_1216/config/sj_crosswalk.param.yaml 성주/v3_1216/config/sj_lane_change.param.yaml ~/sj/
# 카메라용 가상환경 (시연 데스크탑: Python 3.10, carla 0.9.15, ultralytics 8.4, opencv-python)
python3 -m venv ~/sj/venv-cam && ~/sj/venv-cam/bin/pip install carla==0.9.15 ultralytics opencv-python
# YOLO 가중치 yolov8n.pt 는 처음 실행 때 내려받음 (cam_yolo.py 는 실행한 폴더에서 찾음)
```

override 파일 안의 경로는 `${HOME}/campus_mobility_sim/...`(규민 인계 묶음)과 `${HOME}/sj/...`를 쓴다.

## 실행

```bash
VEH_COMPOSE=$HOME/sj/sj_veh_cw_st.override.yaml nohup bash 찬일2/v5/tools/tour_life.sh > ~/tour_life.log 2>&1 &
~/sj/venv-cam/bin/python 성주/v4_final/tools/cam_yolo.py --res 640x360
```

안전 감시 명령(컨테이너 안): `ros2 topic pub -1 /safety_supervisor/cmd std_msgs/msg/String "{data: clear}"` (접촉 잠금 풀기, 운영자가 확인한 뒤)
