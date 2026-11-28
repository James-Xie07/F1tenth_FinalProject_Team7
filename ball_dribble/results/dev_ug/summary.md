# improved {"unstick_time": 2.0, "safety_margin_free": 0.02, "safety_governor": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 1 | 100% | 100% | 89% | 0.0 | 0 | 0 | 0 | 28.1 | 97% | 0.056 | 15.1 | 0 | success 1 |
| between | 2 | 100% | 100% | 70% | 1.0 | 0 | 0 | 0 | 30.9 | 97% | 0.022 | 15.1 | 0 | success 2 |
| direct | 3 | 67% | 67% | 67% | 1.7 | 0 | 0 | 0 | 31.6 | 69% | 0.206 | 14.4 | 0 | success 2, ball_lost 1 |
| level1 | 3 | 100% | 100% | 97% | 1.0 | 0 | 0 | 0 | 30.1 | 98% | 0.045 | 14.2 | 0 | success 3 |
| level2 | 4 | 75% | 75% | 76% | 1.2 | 0 | 0 | 0 | 30.0 | 76% | 0.166 | 14.3 | 0 | success 3, ball_lost 1 |
| level3 | 8 | 100% | 100% | 98% | 0.8 | 0 | 0 | 0 | 30.9 | 98% | 0.031 | 13.7 | 0 | success 8 |
| level4 | 5 | 60% | 60% | 67% | 2.8 | 0 | 0 | 0 | 35.0 | 78% | 0.284 | 13.7 | 0 | success 3, stalled 1, ball_lost 1 |
| narrow | 3 | 100% | 100% | 97% | 0.7 | 0 | 0 | 0 | 30.2 | 98% | 0.032 | 13.0 | 0 | success 3 |
| near_ball | 1 | 100% | 100% | 85% | 3.0 | 0 | 0 | 0 | 53.9 | 98% | 0.268 | 12.5 | 0 | success 1 |
| near_target | 4 | 25% | 25% | 72% | 1.5 | 0 | 0 | 0 | 30.5 | 47% | 0.143 | 12.6 | 0 | stalled 2, success 1, ball_lost 1 |
| separation | 4 | 50% | 50% | 45% | 1.5 | 0 | 0 | 1 | 28.7 | 62% | 0.114 | 12.9 | 0 | success 2, ball_lost 2 |
| sudden | 3 | 67% | 67% | 68% | 1.7 | 0 | 0 | 0 | 31.6 | 69% | 0.289 | 12.0 | 0 | success 2, ball_lost 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 41 | 76% | 76% | 78% | 1.4 | 0 | 0 | 1 | 31.7 | 81% | 0.133 | 13.6 | 0 | success 31, ball_lost 7, stalled 3 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 41 | 76% | 76% | 78% | 1.4 | 0 | 0 | 1 | 31.7 | 81% | 0.133 | 13.6 | 0 | success 31, ball_lost 7, stalled 3 |
