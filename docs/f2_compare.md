# F2 비교표: OpenCV 규칙 판정 vs VLM (2026-12-02 14:26)

- VLM: qwen2.5vl:7b (Ollama, 로컬 GPU), temperature 0, JSON 스키마 강제 (값은 열거형 안에서만)
- OpenCV: ros2/placard.py (흰 판 -> 원근 펴기 -> Hu 모멘트·면적비, 색 다섯 투표), ros2/search_buoy.py (HSV 덩어리 + 라이다)
- A1·A2 의 판 위치는 OpenCV 판 찾기가 정함 -> 분류만 비교. A3 는 VLM 이 판 찾기까지 함 (OpenCV 쪽 대응 결과는 tools/test_placard.py: 10/10 프레임, 오분류 0)

| 과제 | 수 | OpenCV 정확도 [%] | VLM 정확도 [%] | VLM 응답 중앙값 [s] |
|---|---|---|---|---|
| A1 도킹 표식 판 (실제 프레임) | 22 | 100 | 100 | 0.23 |
| A2 도킹 표식 판 (기호 색 바꿔 칠함) | 15 | 100 | 100 | 0.23 |
| A3 화면 전체에서 표식 목록 (판 찾기 포함) | 10 | - | 70 | 0.58 |
| B1 탐색 부표 색 (화면 가운데), 프롬프트 v1 | 15 | 100 | 67 | 0.18 |
| B2 탐색 부표 색 (화면 가운데), 프롬프트 v2: 원기둥으로 바로잡음 | 15 | 100 | 100 | 0.17 |

| 과제 | 항목 | 정답 | OpenCV | VLM |
|---|---|---|---|---|
| A1 | d_far bay-8.6 | blue square | O blue square | O blue square |
| A1 | d_far bay+0.0 | green circle | O green circle | O green circle |
| A1 | d_far bay+8.6 | red triangle | O red triangle | O red triangle |
| A3 | d_far | blue square; green circle; red triangle | - | O blue square; green circle; red triangle |
| A1 | d_look bay+0.0 | green circle | O green circle | O green circle |
| A3 | d_look | green circle | - | X green circle; red triangle |
| A1 | d_look_e bay+0.0 | green circle | O green circle | O green circle |
| A1 | d_look_e bay+8.6 | red triangle | O red triangle | O red triangle |
| A3 | d_look_e | green circle; red triangle | - | O green circle; red triangle |
| A1 | d_look_w bay-8.6 | blue square | O blue square | O blue square |
| A1 | d_look_w bay+0.0 | green circle | O green circle | O green circle |
| A3 | d_look_w | blue square; green circle | - | O blue square; green circle |
| A1 | d_near bay+0.0 | green circle | O green circle | O green circle |
| A3 | d_near | green circle | - | O green circle |
| A1 | d_obl_e bay-8.6 | blue square | O blue square | O blue square |
| A1 | d_obl_e bay+0.0 | green circle | O green circle | O green circle |
| A1 | d_obl_e bay+8.6 | red triangle | O red triangle | O red triangle |
| A3 | d_obl_e | blue square; green circle; red triangle | - | X green circle; red triangle |
| A1 | d_obl_w bay-8.6 | blue square | O blue square | O blue square |
| A1 | d_obl_w bay+0.0 | green circle | O green circle | O green circle |
| A1 | d_obl_w bay+8.6 | red triangle | O red triangle | O red triangle |
| A3 | d_obl_w | blue square; green circle; red triangle | - | O blue square; green circle; red triangle |
| A1 | d_wp1 bay-8.6 | blue square | O blue square | O blue square |
| A1 | d_wp1 bay+0.0 | green circle | O green circle | O green circle |
| A1 | d_wp1 bay+8.6 | red triangle | O red triangle | O red triangle |
| A3 | d_wp1 | blue square; green circle; red triangle | - | O blue square; green circle; red triangle |
| A1 | d_yaw_l bay-8.6 | blue square | O blue square | O blue square |
| A1 | d_yaw_l bay+0.0 | green circle | O green circle | O green circle |
| A3 | d_yaw_l | blue square; green circle | - | X green circle |
| A1 | d_yaw_r bay+0.0 | green circle | O green circle | O green circle |
| A1 | d_yaw_r bay+8.6 | red triangle | O red triangle | O red triangle |
| A3 | d_yaw_r | green circle; red triangle | - | O green circle; red triangle |
| A2 | red square | red square | O red square | O red square |
| A2 | red circle | red circle | O red circle | O red circle |
| A2 | red triangle | red triangle | O red triangle | O red triangle |
| A2 | green square | green square | O green square | O green square |
| A2 | green circle | green circle | O green circle | O green circle |
| A2 | green triangle | green triangle | O green triangle | O green triangle |
| A2 | blue square | blue square | O blue square | O blue square |
| A2 | blue circle | blue circle | O blue circle | O blue circle |
| A2 | blue triangle | blue triangle | O blue triangle | O blue triangle |
| A2 | yellow square | yellow square | O yellow square | O yellow square |
| A2 | yellow circle | yellow circle | O yellow circle | O yellow circle |
| A2 | yellow triangle | yellow triangle | O yellow triangle | O yellow triangle |
| A2 | orange square | orange square | O orange square | O orange square |
| A2 | orange circle | orange circle | O orange circle | O orange circle |
| A2 | orange triangle | orange triangle | O orange triangle | O orange triangle |
| B1 | o_grn_000 | green | O green | O green |
| B2 | o_grn_000 | green | O green | O green |
| B1 | o_grn_090 | green | O green | O green |
| B2 | o_grn_090 | green | O green | O green |
| B1 | o_grn_180 | green | O green | O green |
| B2 | o_grn_180 | green | O green | O green |
| B1 | o_grn_270 | green | O green | O green |
| B2 | o_grn_270 | green | O green | O green |
| B1 | o_red_000 | red | O red | X green |
| B2 | o_red_000 | red | O red | O red |
| B1 | o_red_090 | red | O red | X green |
| B2 | o_red_090 | red | O red | O red |
| B1 | o_red_180 | red | O red | X none |
| B2 | o_red_180 | red | O red | O red |
| B1 | o_red_270 | red | O red | O red |
| B2 | o_red_270 | red | O red | O red |
| B1 | o_ylw_000 | yellow | O yellow | O yellow |
| B2 | o_ylw_000 | yellow | O yellow | O yellow |
| B1 | o_ylw_090 | yellow | O yellow | X green |
| B2 | o_ylw_090 | yellow | O yellow | O yellow |
| B1 | o_ylw_180 | yellow | O yellow | X green |
| B2 | o_ylw_180 | yellow | O yellow | O yellow |
| B1 | o_ylw_270 | yellow | O yellow | O yellow |
| B2 | o_ylw_270 | yellow | O yellow | O yellow |
| B1 | s_grn | green | O green | O green |
| B2 | s_grn | green | O green | O green |
| B1 | s_red | red | O red | O red |
| B2 | s_red | red | O red | O red |
| B1 | s_ylw | yellow | O yellow | O yellow |
| B2 | s_ylw | yellow | O yellow | O yellow |
