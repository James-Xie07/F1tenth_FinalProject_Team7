# improved {}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| direct | 1 | 100% | 100% | 73% | 5.0 | 0 | 0 | 0 | 32.9 | 98% | 0.062 | 10.8 | 0 | success 1 |
| level1 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 26.4 | 97% | 0.066 | 14.8 | 0 | success 1 |
| level2 | 1 | 100% | 100% | 73% | 5.0 | 0 | 0 | 0 | 32.9 | 98% | 0.062 | 15.1 | 0 | success 1 |
| level3 | 2 | 100% | 100% | 85% | 3.0 | 0 | 0 | 1 | 31.8 | 98% | 0.055 | 15.2 | 0 | success 2 |
| level4 | 2 | 50% | 50% | 47% | 2.0 | 0 | 0 | 0 | 28.6 | 61% | 0.195 | 15.1 | 0 | success 1, ball_lost 1 |
| narrow | 1 | 100% | 100% | 81% | 4.0 | 0 | 0 | 0 | 32.4 | 98% | 0.089 | 14.7 | 0 | success 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 8 | 88% | 88% | 74% | 3.0 | 0 | 0 | 1 | 30.9 | 88% | 0.097 | 14.5 | 0 | success 7, ball_lost 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 8 | 88% | 88% | 74% | 3.0 | 0 | 0 | 1 | 30.9 | 88% | 0.097 | 14.5 | 0 | success 7, ball_lost 1 |
