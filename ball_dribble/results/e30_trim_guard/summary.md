# baseline {"min_drive_speed": 0.3, "wall_guard": true, "safety_margin_free": 0.05, "safety_margin": 0.03}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 5 | 40% | 40% | 34% | 1.0 | 0 | 0 | 0 | 26.8 | 40% | 0.130 | 11.2 | 0 | ball_lost 3, success 2 |
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 122.6 | 99% | 0.038 | 10.6 | 0 | success 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 6 | 50% | 50% | 45% | 0.8 | 0 | 0 | 0 | 58.8 | 50% | 0.107 | 11.0 | 0 | ball_lost 3, success 3 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 6 | 50% | 50% | 45% | 0.8 | 0 | 0 | 0 | 58.8 | 50% | 0.107 | 11.0 | 0 | ball_lost 3, success 3 |
