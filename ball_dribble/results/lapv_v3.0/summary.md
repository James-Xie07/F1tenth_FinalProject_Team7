# fast {"max_speed": 3.0, "mpc_max_speed": 3.0, "chase_speed": 3.0, "profile_brake_scale": 0.7, "mpc_max_accel": 3.0, "mpc_max_brake": 3.0, "speed_up": 2.0, "chase_brake": 2.0}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 56.6 | 99% | 0.062 | 8.8 | 0 | success 1 |
| lap5x2 | 3 | 0% | 0% | 3% | 2.7 | 0 | 0 | 2 | — | 32% | 0.045 | 9.8 | 0 | ball_lost 3 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 25% | 25% | 28% | 2.0 | 0 | 0 | 2 | 56.6 | 48% | 0.050 | 9.6 | 0 | ball_lost 3, success 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 25% | 25% | 28% | 2.0 | 0 | 0 | 2 | 56.6 | 48% | 0.050 | 9.6 | 0 | ball_lost 3, success 1 |
