# improved {"safety_speed_aware": true, "recover_reverse": true, "safety_latch": true}

| group | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| level3 | 1 | 100% | 100% | 71% | 6.0 | 0 | 0 | 1 | 36.9 | 98% | 0.083 | 10.7 | 0 | success 1 |
| level4 | 1 | 0% | 0% | 47% | 2.0 | 0 | 0 | 1 | — | 24% | 0.706 | 8.6 | 0 | stalled 1 |
| narrow | 1 | 100% | 100% | 83% | 3.0 | 0 | 0 | 0 | 32.4 | 98% | 0.090 | 11.1 | 0 | success 1 |
| separation | 1 | 0% | 0% | 26% | 10.0 | 0 | 0 | 0 | — | 100% | 0.176 | 9.1 | 0 | stalled 1 |

| all | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| all | 4 | 50% | 50% | 57% | 5.2 | 0 | 0 | 2 | 34.6 | 80% | 0.263 | 9.9 | 0 | success 2, stalled 2 |

| feasible | n | succ | reach | contact | losses | car-obs | car-wall | ball-obs | t_target | progress | ball_err | mpc_ms | mpc_fail | failure modes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| feasible | 4 | 50% | 50% | 57% | 5.2 | 0 | 0 | 2 | 34.6 | 80% | 0.263 | 9.9 | 0 | success 2, stalled 2 |
