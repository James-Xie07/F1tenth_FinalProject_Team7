# improved {"unstick_time": 2.0}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| direct | 1 | 0% | 0% | 12% | 2.0 | 0 | 0 | 0 | — | 11% | 0.528 | 17.6 | 0 | ball_lost 1 |
| level4 | 3 | 33% | 33% | 64% | 2.3 | 0 | 0 | 0 | 37.9 | 66% | 0.401 | 16.0 | 0 | stalled 1, success 1, ball_lost 1 |
| near_ball | 1 | 100% | 100% | 86% | 4.0 | 0 | 0 | 0 | 55.5 | 98% | 0.296 | 16.2 | 0 | success 1 |
| near_target | 3 | 0% | 0% | 73% | 1.0 | 0 | 0 | 0 | — | 29% | 0.189 | 14.9 | 0 | stalled 3 |
| separation | 1 | 0% | 0% | 9% | 1.0 | 0 | 0 | 0 | — | 36% | 0.010 | 16.1 | 0 | ball_lost 1 |
| sudden | 1 | 0% | 0% | 96% | 2.0 | 0 | 0 | 0 | — | 14% | 0.842 | 14.5 | 0 | stalled 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 10 | 20% | 20% | 61% | 1.9 | 0 | 0 | 0 | 46.7 | 44% | 0.345 | 15.7 | 0 | stalled 5, ball_lost 3, success 2 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 10 | 20% | 20% | 61% | 1.9 | 0 | 0 | 0 | 46.7 | 44% | 0.345 | 15.7 | 0 | stalled 5, ball_lost 3, success 2 |
