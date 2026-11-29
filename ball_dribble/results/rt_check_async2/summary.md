# improved {"avoid_async": 2}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| level2 | 1 | 100% | 100% | 95% | 1.0 | 0 | 0 | 0 | 27.6 | 97% | 0.013 | 10.4 | 0 | success 1 |
| level3 | 1 | 100% | 100% | 95% | 2.0 | 0 | 0 | 0 | 31.1 | 98% | 0.033 | 10.0 | 0 | success 1 |
| level4 | 2 | 50% | 50% | 80% | 2.5 | 0 | 0 | 0 | 26.3 | 60% | 0.465 | 9.7 | 0 | success 1, stalled 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 75% | 75% | 88% | 2.0 | 0 | 0 | 0 | 28.3 | 79% | 0.244 | 10.0 | 0 | success 3, stalled 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 75% | 75% | 88% | 2.0 | 0 | 0 | 0 | 28.3 | 79% | 0.244 | 10.0 | 0 | success 3, stalled 1 |
