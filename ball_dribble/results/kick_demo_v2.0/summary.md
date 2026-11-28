# fast {"max_speed": 2.0, "mpc_max_speed": 2.0, "chase_speed": 2.0, "kick_mode": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| level0 | 3 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 11.8 | 98% | 0.061 | 15.1 | 0 | success 3 |
| level1 | 2 | 100% | 100% | 93% | 0.5 | 0 | 0 | 0 | 11.1 | 97% | 0.037 | 16.0 | 0 | success 2 |
| level2 | 2 | 50% | 50% | 56% | 0.5 | 0 | 0 | 0 | 9.7 | 55% | 0.420 | 15.4 | 0 | success 1, ball_lost 1 |
| level3 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 10.3 | 98% | 0.017 | 16.9 | 0 | success 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 8 | 88% | 88% | 87% | 0.2 | 0 | 0 | 0 | 11.1 | 87% | 0.139 | 15.6 | 0 | success 7, ball_lost 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 8 | 88% | 88% | 87% | 0.2 | 0 | 0 | 0 | 11.1 | 87% | 0.139 | 15.6 | 0 | success 7, ball_lost 1 |
