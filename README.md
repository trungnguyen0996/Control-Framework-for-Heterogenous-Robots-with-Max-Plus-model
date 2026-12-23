# Max-Plus Pacing for a Heterogeneous Robot Cell — Data and Code

Data and code accompanying the paper

> T.-T. Nguyen, V.-T. Ngo, A.-T. Nguyen, M.-D. Kieu, "Physical Evaluation of a Hierarchical
> Coordination and Max-Plus Pacing Framework for Heterogeneous Industrial Robots,"
> *ASME Journal of Dynamic Systems, Measurement, and Control*, submitted 2026.


The repository contains the robot programs (RAPID), the three Coordinators with the pacing
layer (C#, .NET 8), the feeder firmware (Arduino), the raw event logs of every experimental run, and the scripts that
reproduce the tables and figures of the paper from these logs.

## Repository structure

```
.
├── coordinator/                 Coordinators (C#, .NET 8); one project per robot
│   ├── ABBCoordinator_Delta/    Delta Coordinator + pacing layer + feeder client
│   │                            (pacing law: Coordinator_Delta.cs; parameters: Config_Delta.cs)
│   ├── ABBCoordinator_IRB/      IRB 1200 Coordinator (shared-station gates at C3)
│   ├── ABBCoordinator_Yumi/     YuMi Coordinator (one EVENT socket per arm task)
│   └── Shared/                  compiled into the projects above:
│                                MaxPlusModel.cs (online estimator, max-plus model, Karp's algorithm,
│                                control levels L0–L2), DropSpotGate.cs (drop-spot rule at C2)
├── rapid/                       device layer: RAPID modules
│   ├── delta/                   DeltaSortPick3.modx   (OmniCore C30)
│   ├── irb1200/                 IRB_PickPlace.modx    (OmniCore E10)
│   └── yumi/                    YuMi_PickPlace_L.mod, YuMi_PickPlace_R.mod (IRC5)
├── feeder/                      Feeder_rate.ino: Arduino Uno firmware of the servo feeder
├── data/raw/<scenario>/<mode>/run<i>/{Delta,IRB,YuMi}.csv
├── analysis/                    one script per table/figure
├── figures/
├── LICENSE                      code: MIT
└── LICENSE-data                 data: CC BY 4.0
```

## Experimental runs in `data/raw`

| Scenario | Folder | Runs | Parts placed per run |
|---|---|---|---|
| E1 nominal, L0 | `E1/L0` | 2 | 50 |
| E1 nominal, L1 | `E1/L1` | 3 | 50 |
| E1 nominal, L2 | `E1/L2` | 3 | 55–56 |
| E2 slowdown, L0 (stopped at collision) | `E2/L0` | 2 | 1–2 |
| E2 slowdown, L1 | `E2/L1` | 1 | 24 |
| E2 slowdown, L2 | `E2/L2` | 1 | 15 |
| E3 staircase, L2 | `E3/L2` | 1 | 100 |
| E4 hand-off bottleneck, max-cycle rule (A) | `E4/A_maxcycle` | 1 | 16 |
| E4 hand-off bottleneck, max-plus rule (B) | `E4/B_maxplus` | 1 | 20 |

## Data format

One CSV file per robot Coordinator and run; all time stamps share the clock of the
Coordinator computer.

| Column | Meaning |
|---|---|
| `t_unix_ms` | time stamp (ms, Unix epoch) |
| `t_local` | local time (hh:mm:ss.fff) |
| `robot` | `Delta`, `IRB`, `YuMi` |
| `scenario`, `mode`, `run` | run identifiers entered at start-up (`mode` = control level L0, L1, L2). `scenario` is an internal label (`A` for E1–E3, `E` for E4); the experiment E1–E4 of a run is given by its folder |
| `event` | event, command, or estimate (see below) |
| `k` | part index, duration label, or estimate (event-dependent) |
| `value` | numeric value (s), or count |
| `note` | qualifier, e.g. estimator decision `Accepted` / `Rejected` / `Reset` |
| `pacing` | pacing rule: `NONE`, `MAXPLUS`, `MAXCYCLE` |

Mapping of logged events to the notation of the paper (Table 3):

| Paper | Log |
|---|---|
| u(k) | `FEED` (Delta log) |
| x₁(k) | `DELTA_PICKED` |
| d₁ | `DUR` label `D` |
| x₂(k) | `IRB_PICKED` |
| d₂ | `DUR` label `T_I` (`IRB_PICKED` → `IRB_PLACED`) |
| τ_IY | `DUR` label `I1` (`IRB_PICKED` → `IRB_RELEASED`) |
| τ_YI | `DUR` label `Y1` (YuMi vision, 1 s wait, pick) |
| d₃ | `Y1` + `Y23` |
| y(k) | `YUMI_PLACED` |
| λ̂ and critical circuit | `LAMBDA`: `k` = λ̂, `value` = critical circuit, `note` = circuit means |
| u_p, T_f | `PACING_SET`, `FEED_RATE_SET` |
| hold gate | `HOLDING_START` / `HOLDING_END` (IRB log) |
| parts on C2 | `C2_PARTS` |

## Reproducing the results

Requires Python ≥ 3.9; the figure scripts also need matplotlib (`pip install -r requirements.txt`).

```bash
python analysis/run_all.py      # all tables and figures; text output in analysis/output.txt
```

| Paper item | Script | Input |
|---|---|---|
| Table 3, Eq. (20) (medians, matrices A, B, C, λ̂) | `analysis/model_table3_eq20.py` | E1, L2, 3 runs pooled |
| Table 5 (nominal operation) | `analysis/e1_nominal.py` | E1, all modes |
| Table 3 rows τ_v, d₃⁰; Sec. 6.2 (L0 vs L2) | `analysis/waiting_free_d3.py` | E1, all modes |
| Fig. 7 | `analysis/fig7_nominal.py` → `figures/fig7_nominal.png` | E1, L2, run 1 |
| Table 6, Eqs. (14)–(15) | `analysis/e2_slowdown.py` | E2 |
| Table 7, Fig. 8 | `analysis/e3_staircase_fig8.py` → `figures/fig8_staircase.png` | E3 |
| Table 8 | `analysis/e4_handoff.py` | E4 |
| Sec. 6.5, one-step prediction (incl. naive prediction x(k−1) + T_f) | `analysis/holdout_onestep.py` | E1 L2, E4 B |
| Table 9 (multi-step prediction over whole windows) | `analysis/multistep_validation.py` | E1–E4 |
| Sec. 6.5, pick delay and part loss (Corollary 1) | `analysis/pick_delay_losses.py` | E1–E4 |
| Table 10 (Monte Carlo γ, estimator replay, margin rules) | `analysis/stochastic_margin.py` | E1–E4 |

Shared code: `analysis/common.py` (log reader, per-part stage times, lost-part detection) and
`analysis/maxplus.py` (max-plus product, Kleene star, Karp's algorithm). Durations are the
waiting-free values reported by the Coordinators (`DUR` rows), i.e. the samples used by the
online estimator. A part counts as lost when it was fed during operation but never picked by
the Delta robot. In E3 the cell
was paused four times for about 1 min (after parts 5, 25, 50, and 75) to adjust the YuMi speed;
the feeder kept running without parts, so the 16 `FEED` events logged during these pauses are
empty strokes, not lost parts. They are detected as pauses of more than 45 s between two Delta
picks and reported separately by `analysis/pick_delay_losses.py`. All scripts run offline on the logs; no robot is needed.

## Running the Coordinators on a cell

Build each project in `coordinator/` with the .NET 8 SDK (`dotnet build`). The robot IP
addresses (private LAN 192.168.0.x), socket ports, the feeder serial port, and all gate and
pacing parameters (`DropSpotClearSec`, `PacingMargin`, `FeederMarginSec`) are set in the
`Config_*.cs` files, the estimator window and acceptance band in `Shared/MaxPlusModel.cs`. Keep
the `Shared` folder next to the three projects. The RAPID modules require the socket
messaging option; robot targets were taught on the authors' cell and must be re-taught on any
other installation.

## Feeder

`feeder/Feeder_rate.ino` runs on an Arduino Uno connected to the Delta Coordinator over USB
serial (115200 baud). Protocol, one line per message:

| Direction | Message | Meaning |
|---|---|---|
| PC → feeder | `RATE:<ms>` | feeding interval in ms (`RATE:0` stops feeding); clamped to 3000–120000 ms |
| PC → feeder | `PING` | connection check |
| feeder → PC | `FEEDER_READY` | at start-up and in reply to `PING` |
| feeder → PC | `OK:<ms>` | acknowledgment of a new interval (logged as `FEED_RATE_ACK`) |
| feeder → PC | `FEED:<n>` | part n pushed onto C1 (logged as `FEED`, input time u(k)) |

Without a Coordinator the feeder runs at the default interval of 10.5 s; if the link is lost
it keeps the last interval received. The interval is timed by the Arduino clock; the measured
intervals in the logs are 0.44 % longer than the commanded values (e.g. 10.547 s for 10.50 s).

## License

Code: MIT License. Data: Creative Commons Attribution 4.0 International (CC BY 4.0).

## Contact

Corresponding author: Van-Tam Ngo, Hanoi University of Industry, tamnv@haui.edu.vn
