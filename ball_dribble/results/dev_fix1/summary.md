# improved {"unstick_time": 2.0, "avoid_dp_order": 2, "avoid_wall_heading": true, "safety_margin_free": 0.02, "safety_governor": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| level1 | 1 | 0% | 0% | 100% | 0.0 | 0 | 0 | 0 | — | -100% | 0.181 | 9.9 | 0 | stalled 1 |
| level3 | 1 | 0% | 0% | 100% | 0.0 | 0 | 0 | 0 | — | -100% | 0.205 | 10.1 | 0 | stalled 1 |
| narrow | 1 | 0% | 0% | 15% | 1.0 | 0 | 0 | 0 | — | 39% | 0.387 | 10.3 | 0 | ball_lost 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 3 | 0% | 0% | 72% | 0.3 | 0 | 0 | 0 | — | -54% | 0.258 | 10.1 | 0 | stalled 2, ball_lost 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 3 | 0% | 0% | 72% | 0.3 | 0 | 0 | 0 | — | -54% | 0.258 | 10.1 | 0 | stalled 2, ball_lost 1 |
