# improved {"recover_reverse": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 1 | 0% | 0% | 0% | 0.0 | 0 | 0 | 0 | — | 0% | — | — | 0 | ball_lost 1 |
| between | 1 | 100% | 100% | 80% | 1.0 | 0 | 0 | 0 | 32.7 | 97% | 0.034 | 9.5 | 0 | success 1 |
| separation | 4 | 0% | 0% | 13% | 4.5 | 0 | 0 | 1 | — | 49% | 0.177 | 10.1 | 0 | ball_lost 3, stalled 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 6 | 17% | 17% | 22% | 3.2 | 0 | 0 | 1 | 32.7 | 49% | 0.148 | 10.0 | 0 | ball_lost 4, success 1, stalled 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 6 | 17% | 17% | 22% | 3.2 | 0 | 0 | 1 | 32.7 | 49% | 0.148 | 10.0 | 0 | ball_lost 4, success 1, stalled 1 |
