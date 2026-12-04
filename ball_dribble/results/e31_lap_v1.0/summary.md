# lap {"max_speed": 1.0, "mpc_max_speed": 1.0, "chase_speed": 1.1}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 65.0 | 99% | 0.052 | 10.1 | 0 | success 1 |
| lap5x2 | 6 | 50% | 50% | 60% | 0.5 | 0 | 0 | 0 | 65.7 | 81% | 0.101 | 11.3 | 0 | success 3, ball_lost 3 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 7 | 57% | 57% | 66% | 0.4 | 0 | 0 | 0 | 65.5 | 84% | 0.094 | 11.1 | 0 | success 4, ball_lost 3 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 7 | 57% | 57% | 66% | 0.4 | 0 | 0 | 0 | 65.5 | 84% | 0.094 | 11.1 | 0 | success 4, ball_lost 3 |
