# Repository guidance for coding agents

## Sessions and budget

- One fresh session per approved stage. Start from its brief; the repo, not
  chat history, is the source of truth.
- Batch commands and checks in scripts; print short summaries; open full logs
  only on failure.
- Re-run a passed check only if its geometry or dependencies changed.
- Max 2 fix attempts per blocker, then STOP: failed criterion, expected vs
  measured, parts, angles, what was tried.
- Never loosen limits, add exclusions or cut coverage to get a PASS.
- End of stage: 10 lines in the brief (changes, results, open issues, next
  step), commit, STOP.

## Execution environment

- Canonical stack: ROS 2 Jazzy + Gazebo Harmonic. Native Ubuntu 24.04 is the
  normal runtime; the Ubuntu 26.04 development PC uses `docker/jazzy/run.sh`.
- ROS 2 Humble, WSL 2, native Windows and Webots are historical. Do not add
  compatibility for them.
- Ask the user before starting a simulation.
- If ROS 2 is unavailable where you run, report the test as "not run; requires
  ROS 2 Jazzy" rather than as a product failure.

## Perception contract

- The neural detector is the required primary perception pipeline.
- Classical HSV/color-based ball recognition must not be used as an automatic
  runtime fallback. A missing or invalid neural model must produce an explicit
  unhealthy/not-ready state or fail startup.
- Gazebo supplies simulated RGB and depth images; downstream Collector, Nav2,
  and Behaviour Tree code must consume only the stable perception ROS 2
  interface shared with the physical OAK-D implementation.
- RGB detections must be fused only with timestamp-matched depth images.
- Perception publishers must emit empty results as a heartbeat, and downstream
  control must expire observations when that heartbeat stops.
- `/perception/ball_detections` is the sole downstream ball-perception
  contract. Its header frame is `camera_link_optical_frame`; XYZ is REP-103
  optical (right, down, forward), while `bearing_rad` is positive left/CCW.
