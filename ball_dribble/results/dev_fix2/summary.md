# improved {"unstick_time": 2.0, "avoid_dp_order": 2, "avoid_wall_heading": true, "safety_margin_free": 0.02, "safety_governor": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| approach_angle | 1 | 100% | 100% | 87% | 1.0 | 0 | 0 | 0 | 28.8 | 98% | 0.257 | 12.5 | 0 | success 1 |
| between | 2 | 100% | 100% | 59% | 1.0 | 0 | 0 | 0 | 37.5 | 97% | 0.078 | 12.5 | 0 | success 2 |
| direct | 3 | 67% | 67% | 77% | 0.7 | 0 | 0 | 0 | 29.0 | 94% | 0.280 | 12.9 | 0 | success 2, ball_lost 1 |
| level1 | 3 | 67% | 67% | 78% | 0.7 | 0 | 0 | 0 | 29.5 | 84% | 0.411 | 12.8 | 0 | success 2, ball_lost 1 |
| level2 | 4 | 75% | 75% | 83% | 0.5 | 0 | 0 | 0 | 28.1 | 95% | 0.269 | 12.9 | 0 | success 3, ball_lost 1 |
| level3 | 8 | 75% | 75% | 80% | 0.9 | 0 | 0 | 0 | 30.9 | 91% | 0.254 | 13.0 | 0 | success 6, ball_lost 2 |
| level4 | 5 | 60% | 60% | 59% | 2.4 | 0 | 0 | 0 | 42.7 | 70% | 0.445 | 13.4 | 0 | success 3, stalled 1, ball_lost 1 |
| narrow | 3 | 33% | 33% | 47% | 0.7 | 0 | 0 | 0 | 30.9 | 67% | 0.304 | 13.0 | 0 | stalled 1, ball_lost 1, success 1 |
| near_ball | 1 | 100% | 100% | 86% | 3.0 | 0 | 0 | 0 | 41.4 | 98% | 0.291 | 12.6 | 0 | success 1 |
| near_target | 4 | 75% | 75% | 86% | 1.2 | 0 | 0 | 0 | 33.7 | 97% | 0.172 | 12.8 | 0 | success 3, stalled 1 |
| separation | 4 | 50% | 50% | 39% | 1.5 | 0 | 0 | 1 | 34.5 | 70% | 0.245 | 12.8 | 0 | success 2, ball_lost 2 |
| sudden | 3 | 67% | 67% | 71% | 1.0 | 0 | 0 | 0 | 33.0 | 94% | 0.271 | 11.2 | 0 | success 2, stalled 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 41 | 68% | 68% | 70% | 1.1 | 0 | 0 | 1 | 33.1 | 86% | 0.281 | 12.8 | 0 | success 28, ball_lost 9, stalled 4 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 41 | 68% | 68% | 70% | 1.1 | 0 | 0 | 1 | 33.1 | 86% | 0.281 | 12.8 | 0 | success 28, ball_lost 9, stalled 4 |
