# lap {"max_speed": 0.8, "mpc_max_speed": 0.8, "chase_speed": 0.9, "ablate_planner": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 78.1 | 99% | 0.046 | 9.5 | 0 | success 1 |
| lap5x2 | 10 | 70% | 70% | 73% | 1.3 | 0 | 0 | 0 | 81.9 | 79% | 0.160 | 10.7 | 0 | success 7, ball_lost 3 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 11 | 73% | 73% | 75% | 1.2 | 0 | 0 | 0 | 81.4 | 81% | 0.150 | 10.6 | 0 | success 8, ball_lost 3 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 11 | 73% | 73% | 75% | 1.2 | 0 | 0 | 0 | 81.4 | 81% | 0.150 | 10.6 | 0 | success 8, ball_lost 3 |
