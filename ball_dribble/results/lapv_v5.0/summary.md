# fast {"max_speed": 5.0, "mpc_max_speed": 5.0, "chase_speed": 5.0, "profile_brake_scale": 0.7, "mpc_max_accel": 3.0, "mpc_max_brake": 3.0, "speed_up": 2.0, "chase_brake": 2.0}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lap0x0 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 56.6 | 99% | 0.062 | 8.8 | 0 | success 1 |
| lap5x2 | 3 | 0% | 0% | 4% | 2.0 | 0 | 0 | 1 | — | 35% | 0.060 | 9.7 | 0 | ball_lost 3 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 25% | 25% | 28% | 1.5 | 0 | 0 | 1 | 56.6 | 51% | 0.060 | 9.5 | 0 | ball_lost 3, success 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 25% | 25% | 28% | 1.5 | 0 | 0 | 1 | 56.6 | 51% | 0.060 | 9.5 | 0 | ball_lost 3, success 1 |
