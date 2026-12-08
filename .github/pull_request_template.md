## What and why

<!-- One or two sentences. Link the issue or field report. -->

## How it was tested

- [ ] CI green (lint, Foxy, Humble and Jazzy build and tests)
- [ ] Tried in the simulator (`ros2 launch dharma_bringup sim.launch.py config:=robots/example`),
      in the dev container or on the robot: <!-- what you ran and saw -->

## Checklist

- [ ] Conventional commit titles (`fix(scripts): ...`, `feat(bringup): ...`)
- [ ] Parameters and launch arguments documented (package README, `config/*.yaml`)
- [ ] CHANGELOG entry for user-visible changes
- [ ] Safety-relevant change (motion, e-stop, limits, robot profile)? Described above and tested
      on the robot
