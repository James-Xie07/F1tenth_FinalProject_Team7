# lap {"max_speed": 0.8, "mpc_max_speed": 0.8, "chase_speed": 0.9, "push_controller": "stanley"}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 77.1 | 99% | 0.022 | — | 0 | success 1 |
| lap5x2 | 10 | 40% | 40% | 42% | 6.1 | 0 | 0 | 0 | 81.8 | 62% | 0.053 | — | 0 | ball_lost 6, success 4 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 11 | 45% | 45% | 47% | 5.5 | 0 | 0 | 0 | 80.9 | 66% | 0.050 | — | 0 | ball_lost 6, success 5 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 11 | 45% | 45% | 47% | 5.5 | 0 | 0 | 0 | 80.9 | 66% | 0.050 | — | 0 | ball_lost 6, success 5 |
