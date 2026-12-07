# Smac State Lattice 동작 조각

`nav2.yaml`의 `planner_server.GridBased`(Smac State Lattice)가 읽는 파일이다.

| 파일 | 운동 모델 | 회전 반경 | 격자 | 방향 수 | 조각 수 |
|---|---|---|---|---|---|
| `diff_r030_3cm_16h.json` | diff(차동 구동, 제자리 회전 포함) | 0.30 m | 0.03 m | 16 | 104(직진 16, 호 56, 제자리 회전 32) |

- **격자는 비용 지도 해상도와 같아야 한다.** Smac(Lyrical 1.5.2)은 둘이 다른지 검사하지 않고 조각을 칸 수로 바꿔 쓰므로, 다르면 경로가 조용히 틀린다. 실물 Cartographer 지도와 `maps/maze_*`는 3 cm, `maps/isaac_room`은 5 cm다. 5 cm 지도에서는 `planner:=navfn`을 쓰거나 5 cm 파일을 따로 만든다.
- 회전 반경 0.30 m는 몸 바깥 반경(0.263 m)보다 조금 크게 잡은 값이다. 제자리 회전 조각이 있어서 좁은 곳에서는 호 대신 제자리 회전을 쓴다.

## 다시 만들기

생성기는 Nav2 소스에만 있다(apt 패키지에는 없음): `nav2_smac_planner/lattice_primitives/generate_motion_primitives.py`. 이 파일은 Nav2 태그 1.5.2(`7b9be248`)의 생성기로 만들었다(2026-12-03, 0.3 s).

```bash
git clone --depth 1 --branch 1.5.2 --filter=blob:none --sparse https://github.com/ros-navigation/navigation2 nav2src
cd nav2src && git sparse-checkout set nav2_smac_planner && cd ..
python3 -m venv --system-site-packages venv_lattice && venv_lattice/bin/pip install rtree   # numpy, matplotlib은 시스템 것
cat > config.json <<'EOF'
{"motion_model": "diff", "turning_radius": 0.3, "grid_resolution": 0.03, "stopping_threshold": 5,
 "num_of_headings": 16, "trajectory_distinctness_ratio": 0.90}
EOF
PYTHONPATH=$PWD/nav2src MPLBACKEND=Agg venv_lattice/bin/python \
  nav2src/nav2_smac_planner/lattice_primitives/generate_motion_primitives.py \
  --config config.json --output diff_r030_3cm_16h.json --visualizations vis
```

`vis/all_trajectories.png`에 조각 전체 그림이 나온다.
