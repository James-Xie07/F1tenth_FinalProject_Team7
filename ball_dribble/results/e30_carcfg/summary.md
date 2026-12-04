# improved {"min_drive_speed": 0.3, "mpc_wall_margin": 0.06, "safety_margin_free": 0.05, "ball_wall_reject": 0.05}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 5 | 60% | 60% | 52% | 1.0 | 0 | 0 | 0 | 27.1 | 59% | 0.062 | 11.0 | 0 | success 3, ball_lost 2 |
| lap5x2 | 2 | 100% | 100% | 97% | 4.0 | 0 | 0 | 0 | 126.8 | 100% | 0.065 | 10.2 | 0 | success 2 |
| separation | 5 | 0% | 0% | 8% | 2.8 | 0 | 0 | 3 | — | 52% | 0.169 | 11.4 | 0 | ball_lost 5 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 12 | 42% | 42% | 41% | 2.2 | 0 | 0 | 3 | 67.0 | 63% | 0.116 | 11.0 | 0 | ball_lost 7, success 5 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 12 | 42% | 42% | 41% | 2.2 | 0 | 0 | 3 | 67.0 | 63% | 0.116 | 11.0 | 0 | ball_lost 7, success 5 |
