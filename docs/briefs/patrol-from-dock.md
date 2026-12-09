# Brief for DharmaController: a patrol from the dock

Most patrols start with the robot on its dock and end there. dharma_bridge now runs that
sequence itself: leave the dock, run the loaded route, dock again at the site's charging point.
The app only starts it, shows where it is, and ends it. Details:
[dharma_bridge README, Dock patrol](../../src/dharma/system/dharma_bridge/README.md#dock-patrol).

## When to offer it

The welcome's `commands` lists `dock_patrol` while docking_node runs (exactly when it lists
`dock_start`). Without it, hide the toggle and start patrols as today.

## UI

- **Toggle "Mulai & akhiri di dock"**, per patrol, next to the start of a patrol. Suggested
  default: on while the robot rests on the dock (state `docking.state` is `docked`, or `charge`
  is `charging`), off otherwise; the operator can change it for this patrol only.
- **Start with the toggle on:** `set_mode {"mode": "auto"}` as today, then `dock_patrol {}`
  instead of `nav_start`. With the toggle off: as today (`nav_start`).
- **While it runs** (state `dock_patrol.phase` is one of `undocking`, `starting`, `patrolling`,
  `returning`, `docking`): show a banner with the phase and `dock_patrol.message`, and the route
  (`dock_patrol.route`, a file name like `20261015_093012.csv`). Suggested labels:

  | `phase`      | Label              | Note                                                           |
  | ------------ | ------------------ | -------------------------------------------------------------- |
  | `undocking`  | Keluar dari dock   | the robot's own program leaves the dock, then a 6 s settle     |
  | `starting`   | Menyiapkan patroli | waits for AUTO and localization, then starts the route         |
  | `patrolling` | Patroli            | the route runs; Pause and Resume as today                      |
  | `returning`  | Kembali ke dock    | docking drives to the charging point (`message`: the distance) |
  | `docking`    | Docking            | aligning, then the robot's own charging program                |
  | `docked`     | Selesai di dock    | the end                                                        |
  | `failed`     | Gagal              | the end; show `message` (why)                                  |
  | `cancelled`  | Dibatalkan         | the end (ended by the operator)                                |

- **End button ("Akhiri")** in every running phase sends `nav_stop`: it ends the dock patrol
  (`cancelled`), stops the route and cancels docking; the robot stays where it is. `dock_cancel`
  ends it the same way. STOP (`estop`) works as always and ends it as `failed`,
  `e-stop engaged`.
- **Pause / Resume** (`nav_pause`, `nav_resume`) during `patrolling`, as today.
- **Start** stays disabled while it runs: `nav_start` and a second `dock_patrol` are refused
  with `a dock patrol is running: nav_stop ends it`. Site changes are refused too.
- **The end** (`docked`, `failed`, `cancelled`): show it once when the phase changes to it (a
  notice; `failed` with its message), then no banner. The state keeps the last dock patrol until
  the next one, so do not take an end phase for a running one. After `failed` or `cancelled`
  offer **Kembali ke dock** (`dock_start`).

## Command and answers

`dock_patrol` takes no arguments. Like the other commands it answers "running" first, then:

- positive: `dock patrol started: leaving the dock` (it was on the dock) or
  `dock patrol started: the route runs, then docking` (it was not);
- negative, refused before anything moves (one line, show it as is):
  `a dock patrol is running: nav_stop ends it`,
  `no docking status: docking_node does not run`, `e-stop engaged: release it first`,
  `REMOTE mode: switch to AUTO first`, `no active site: load a site first`,
  `the active site has no charging point: mark_dock sets it`,
  `mapping <site>: stop mapping first`,
  `not localized: the route and the charging point are map poses`,
  `the robot is docking: wait for it or stop docking first`,
  `the robot's charge task runs (<state>)`, `no route loaded: load_route first`,
  `a route is running: stop it first`, `the battery is critical: let it charge first`,
  `the loaded route is not of <site>: load one of its routes first`,
  `a site change is running: wait for it`;
- negative after its first call: `undocking failed: <why>`,
  `starting the route failed: <why>`, or how it ended meanwhile (`e-stop engaged`, ...).

## State

`dock_patrol: {phase, message, route}`, present once a dock patrol ran since the bridge started
(absent before). `phase` as above; `message` says what the phase waits for (e.g.
`waiting to start the route: REMOTE mode`), docking's message while docking drives, or why it
ended (e.g. `the route ended OFF_PATH: ...`, `docking ended: ...`, `ended by nav_stop`,
`the route cannot start: not localized`). `docking` and `nav` keep their meaning beside it.

## A lost link

The sequence runs in the bridge, not in the app: a lost link does not stop it, and the robot
finishes the route and docks. A session that ends drops the command's answer, so after a
reconnect take the phase from the state's `dock_patrol`, never wait for the answer. Do not
chain the steps (`dock_stop`, `nav_start`, `dock_start`) from the app.
