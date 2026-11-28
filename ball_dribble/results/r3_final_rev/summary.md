# improved {}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| direct | 1 | 0% | 0% | 12% | 2.0 | 0 | 0 | 0 | — | 11% | 0.528 | 16.2 | 0 | ball_lost 1 |
| level2 | 1 | 0% | 0% | 12% | 2.0 | 0 | 0 | 0 | — | 11% | 0.528 | 16.5 | 0 | ball_lost 1 |
| level4 | 3 | 33% | 33% | 58% | 2.7 | 0 | 0 | 0 | 39.3 | 66% | 0.400 | 18.2 | 0 | stalled 1, success 1, ball_lost 1 |
| near_ball | 1 | 100% | 100% | 90% | 2.0 | 0 | 0 | 0 | 60.8 | 98% | 0.328 | 17.5 | 0 | success 1 |
| near_target | 2 | 0% | 0% | 47% | 3.0 | 0 | 0 | 0 | — | 94% | 0.212 | 15.2 | 0 | stalled 1, ball_lost 1 |
| separation | 1 | 0% | 0% | 8% | 2.0 | 0 | 0 | 0 | — | 17% | 0.357 | 10.1 | 0 | ball_lost 1 |
| sudden | 1 | 0% | 0% | 11% | 2.0 | 0 | 0 | 0 | — | 12% | 0.783 | 15.1 | 0 | ball_lost 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 10 | 20% | 20% | 40% | 2.4 | 0 | 0 | 0 | 50.0 | 53% | 0.415 | 16.0 | 0 | ball_lost 6, stalled 2, success 2 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 10 | 20% | 20% | 40% | 2.4 | 0 | 0 | 0 | 50.0 | 53% | 0.415 | 16.0 | 0 | ball_lost 6, stalled 2, success 2 |
