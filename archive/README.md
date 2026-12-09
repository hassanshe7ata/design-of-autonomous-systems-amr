# Archive

Old code that is no longer used or launched, kept for the report.
Not built, not installed.

- `pid_controller.py`: single-loop PID on the image error. Replaced by pure pursuit
  (a D term on the mixed error could steer the wrong way, see the docstring of
  `pure_pursuit_controller.py`).
- `two_loop_controller.py`: heading loop inside a lateral loop. Never tuned.

To run one again, copy it back to `src/amr_robot/scripts/`, add it to `CMakeLists.txt`
and to `mission1.launch.py`.
