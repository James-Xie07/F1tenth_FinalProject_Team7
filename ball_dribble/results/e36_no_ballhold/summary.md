# lap {"max_speed": 0.8, "mpc_max_speed": 0.8, "chase_speed": 0.9, "mpc_ball_hold": false}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 99% | 1.0 | 0 | 0 | 0 | 78.4 | 99% | 0.045 | 9.2 | 0 | success 1 |
| lap5x2 | 10 | 0% | 0% | 17% | 2.5 | 0 | 0 | 1 | — | 46% | 0.104 | 9.7 | 0 | ball_lost 10 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 11 | 9% | 9% | 25% | 2.4 | 0 | 0 | 1 | 78.4 | 51% | 0.099 | 9.7 | 0 | ball_lost 10, success 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 11 | 9% | 9% | 25% | 2.4 | 0 | 0 | 1 | 78.4 | 51% | 0.099 | 9.7 | 0 | ball_lost 10, success 1 |
