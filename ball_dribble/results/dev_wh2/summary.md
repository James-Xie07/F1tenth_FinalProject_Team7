# improved {"unstick_time": 2.0, "avoid_dp_order": 2, "avoid_wall_heading": true, "safety_margin_free": 0.02, "safety_governor": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| direct | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 30.7 | 98% | 0.254 | 13.1 | 0 | success 1 |
| level4 | 3 | 33% | 33% | 38% | 2.0 | 0 | 0 | 1 | 42.7 | 53% | 0.456 | 12.9 | 0 | ball_lost 2, success 1 |
| near_ball | 1 | 100% | 100% | 87% | 2.0 | 0 | 0 | 0 | 39.8 | 99% | 0.322 | 12.9 | 0 | success 1 |
| near_target | 3 | 0% | 0% | 85% | 2.0 | 0 | 0 | 0 | — | -36% | 0.114 | 12.1 | 0 | stalled 2, ball_lost 1 |
| separation | 1 | 0% | 0% | 9% | 1.0 | 0 | 0 | 0 | — | 39% | 0.273 | 11.8 | 0 | ball_lost 1 |
| sudden | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 30.9 | 98% | 0.273 | 12.5 | 0 | success 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 10 | 40% | 40% | 66% | 1.5 | 0 | 0 | 1 | 36.0 | 38% | 0.283 | 12.5 | 0 | success 4, ball_lost 4, stalled 2 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 10 | 40% | 40% | 66% | 1.5 | 0 | 0 | 1 | 36.0 | 38% | 0.283 | 12.5 | 0 | success 4, ball_lost 4, stalled 2 |
