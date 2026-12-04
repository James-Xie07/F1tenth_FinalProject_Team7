# improved {"min_drive_speed": 0.3}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 5 | 60% | 60% | 50% | 1.6 | 0 | 0 | 0 | 27.7 | 59% | 0.057 | 11.7 | 0 | success 3, ball_lost 2 |
| lap5x2 | 2 | 100% | 100% | 96% | 6.5 | 0 | 0 | 0 | 127.7 | 100% | 0.074 | 12.0 | 0 | success 2 |
| separation | 5 | 20% | 20% | 16% | 2.2 | 0 | 0 | 0 | 27.6 | 47% | 0.132 | 11.2 | 0 | ball_lost 4, success 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 12 | 50% | 50% | 44% | 2.7 | 0 | 0 | 0 | 61.0 | 61% | 0.098 | 11.5 | 0 | ball_lost 6, success 6 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 12 | 50% | 50% | 44% | 2.7 | 0 | 0 | 0 | 61.0 | 61% | 0.098 | 11.5 | 0 | ball_lost 6, success 6 |
