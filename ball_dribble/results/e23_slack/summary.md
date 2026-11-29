# improved {"safety_speed_aware": true, "recover_reverse": true, "safety_stop_slack": -0.05}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| level2 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 26.4 | 97% | 0.030 | 10.6 | 0 | success 1 |
| level3 | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 30.1 | 98% | 0.074 | 10.5 | 0 | success 1 |
| level4 | 1 | 0% | 0% | 11% | 1.0 | 1 | 0 | 0 | — | 27% | 0.402 | 10.2 | 0 | vehicle_collision 1 |
| narrow | 1 | 100% | 100% | 100% | 0.0 | 0 | 0 | 0 | 30.1 | 98% | 0.073 | 10.8 | 0 | success 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 75% | 75% | 78% | 0.2 | 1 | 0 | 0 | 28.9 | 80% | 0.145 | 10.5 | 0 | success 3, vehicle_collision 1 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 75% | 75% | 78% | 0.2 | 1 | 0 | 0 | 28.9 | 80% | 0.145 | 10.5 | 0 | success 3, vehicle_collision 1 |
