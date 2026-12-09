# HomeBody notes (task 3.3, step 1)

What HomeBody (Stanford-TML/homebody) does for skills, memory and the SAM2 start point, and what of it fits
humanoidHarness. Written 2026-12-09 for `docs/ROADMAP.md`, task 3.3.

## Sources and how far to trust them

- Code: github.com/Stanford-TML/homebody, commit `d7eb208` (2026-11-17). Paths below starting with `src/`,
  `guides/`, `tools/` or `configs/` are in that repository.
- Paper: no paper exists yet. The "Paper" button on the project page says "coming soon" (`docs/index.html` in the
  repository, and the live page tml.stanford.edu/homebody on 2026-12-09). Other papers cite only the project page.
  So "the paper" below means the project page, sections "Our Implementation" and "FAQ".
- Every statement below comes from code that I read. A statement from the project page alone is marked
  "(page only)". I did not run HomeBody.

## 1. Skills and memory between sessions, and how a skill becomes trusted

### Skills are hand-written code, not learned

A HomeBody skill is one Python module that a person writes in `src/homebody/skills/`. The module declares
`PROMPT`, `NEEDS`, `FAILURES`, `prepare` and `execute` (README, "How do I add a skill?"). The list of skills
is the tuple `SKILLS = ("navigate", "pick", "place")` in `src/homebody/skills/registry.py`. The skills persist
between sessions because they are source code in the repository.

Nothing in HomeBody writes a new skill or compiles agent steps into code. A search of the repository for
promotion, trust, compile and skill-library mechanisms finds none. The project page calls the skill set an
"expandable skill library", but "expandable" means that a person adds a module ("Add your own skill" section).

### How a skill becomes trusted

HomeBody has two gates. Neither one counts successful runs.

1. A code gate at import. `declared()` in `src/homebody/skills/contract.py` (line 146) refuses a module that
   lacks a declaration, whose `NEEDS` names a command that the `Robot` interface does not have, or whose
   `PROMPT` does not start with the skill name. A passive skill (one that does not move) cannot declare motor
   commands.
2. A human gate on hardware. `readiness()` in `src/homebody/backends/real.py` always reports
   `"physical_qualification": False`. `guides/real-long-horizon.md`, section "Qualification before deployment",
   says that a supervised physical test must cover grasp retention, depth scale, STOP while carrying and more.
   It also says that "a passing software check does not replace this qualification". The code does not record
   when this qualification is done.

At run time, each skill attempt ends in one `Result` with a code from the skill's `FAILURES` tuple
(`src/homebody/skills/contract.py`, class `Result`, and `Runner`). The model reads the code and chooses the
next step.

### Memory between sessions

HomeBody keeps three kinds of state between sessions.

- Photo memory (REAL only). The `remember` skill saves the current photo, the robot's map pose `[x, y, yaw]`,
  optional depth and a text note (`src/homebody/skills/remember.py`). The `recall` skill returns the stored photos
  nearest to a map pose. It does not search the text notes (`src/homebody/skills/recall.py`, `PROMPT`).
- How the store works (`src/homebody/memory/store.py`). One folder per named memory, default
  `~/.local/state/homebody/memory/<name>` (`src/homebody/__main__.py`, line 269). One `memory.json` holds the
  records and the removals. Every write goes to a temporary file first and then replaces the old file. Each
  photo is stored under its SHA-256 hash, and every read compares the hash.
- Map binding (`src/homebody/memory/binding.py`). The store records a hash of the navigation map. If the
  robot runs on a different map, the store refuses to open. This prevents old poses from being used in a new
  room.
- Scene prior (SIM and REAL). A `semantics.json` per scene holds labels and descriptions from the Real2Sim
  reconstruction. The prompt gives it to the model as "Initial-scene memory"
  (`src/homebody/session/session.py`, line 267, and `src/homebody/session/real.py`).
- Run records. Each run writes `runs/session-<time>-<id>/` (README, "After a run"). These are logs for
  people and tools, not memory that the model reads in a later session.

## 2. How HomeBody gives SAM2 a start point without an agent

It does not. In every HomeBody path that uses SAM2, the model supplies the start point.

- The `pick` skill takes `point_normalized_1000 [x, y]`, "a pixel in the middle of the object's body"
  (`src/homebody/skills/pick.py`, `PROMPT`, line 37).
- On the real robot, `select_target()` converts that point to a pixel and calls the tracker
  (`src/homebody/backends/real.py`, line 259). The tracker runs one SAM2 point prompt with three candidate
  masks (`src/homebody/primitives/cameras/tracking.py`, `select()`, line 276). `choose_mask()` (line 86)
  keeps a mask that covers the pixel, is smaller than 25 % of the image and is not a flat "slab" under the
  object.
- After that first point, SAMURAI tracks the mask in later frames (`_Track.update()` in the same file). SAMURAI
  is SAM2 video tracking plus a Kalman filter, a motion predictor. So the arm can correct its approach with no
  new model decision ("How does HomeBody correct mistakes and retry?", page). Tracking replaces later start
  points. It does not replace the first one.
- In SIM, HomeBody does not run SAM2. MuJoCo renders one label per object (`src/homebody/backends/mujoco.py`,
  `_make_labels()`, lines 179 and 262), and the click selects a label.
- The scripted run with no model, `tools/check_manipulation.py`, finds each object by its name in the
  simulator's labels (`target_click(frame, step.label)`, line 208). This works only in simulation.

No text detector and no automatic masks exist in HomeBody. A search for Grounding DINO, OWL, YOLO, Florence
and automatic mask generation finds nothing. The vendored SAM2 copy (`vendor/samurai/sam2/`) does not even
include `automatic_mask_generator.py`.

### Models and time per call

| Step | Model | Where it runs | Time per call |
|---|---|---|---|
| Start point | The task model (GPT Astra or Claude Opus 5.5, README "Models") | remote API | not published |
| Mask from the point | SAM 2.1 Hiera Tiny, `sam2.1_hiera_tiny.pt` (`configs/real.example.json`) | CUDA by default (`src/homebody/backends/real_config.py`, line 30) | not published |
| Tracking | the same weights through SAMURAI (`configs/samurai/sam2.1_hiera_t.yaml`) | CUDA | not published |
| Depth | Fast-FoundationStereo on D435i stereo images (page, FAQ) | GPU | not published |

HomeBody publishes no time per call. The code measures only the SAM2 warmup and stores it in
`warmup_result["seconds"]` (`tracking.py`, `warmup()`). The page says that everything runs on one laptop with an
RTX 4090 and that "GPT Astra's reasoning latency introduces pauses between skills" (page, "Scope and
limitations"). One hint about speed: `select_target()` takes a new camera frame after the click, because
"Click segmentation can take longer than a control freshness window". That window is
`camera_max_age_s = 0.5` s (`real_config.py`, line 31). So one SAM2 select plus track setup can take more than
0.5 s on their GPU. This is an inference, not a measurement.

For our hardware, the only number is the comment in `start_seg.sh`: about 4 s per SAM2 mask on the Jetson CPU.
I did not measure it again. SAM2 is not installed in `vanttec-dev` today (`ModuleNotFoundError: No module named
'sam2'`), so the laptop GPU number is also not measured.

## 3. What fits humanoidHarness and what does not

Our setup: a G1 on a crane with BrainCo Revo2 hands (5 fingers, 6 motors), one table at hip height, the robot
service as the only process that commands the robot, and agents that reach it only through tools.

### Fits

- A declared contract per skill. Each controller can declare the service tools that it calls and the reason
  codes that it can return. A check like `declared()` can then refuse a controller before it enters the
  library. This is the same idea as `tool_catalog()` and `motion.REASONS`, applied to `code/<task>/controller.py`.
- One result code per attempt. HomeBody's `Result.code` matches our `refused` error with a `reason`. A verified
  skill can return one code, and an agent that calls the skill as a tool can act on it.
- Bounded local retries, then hand the reason to the model ("How does HomeBody correct mistakes and retry?",
  page). This fits the laundry goal, where an agent calls verified skills inside one task.
- The store mechanics. Atomic writes, a SHA-256 hash per file and a binding that refuses data from another
  setup fit `memory/` and the skill library. On the crane there is no map, so the binding must be a hash of
  the calibration: `hand_model.py` constants, camera calibration and the scene name. A verified skill must stop
  being trusted when the calibration changes.
- `choose_mask()`. It picks one of SAM2's three masks with area and "slab" rules. `segment.py` today returns
  one mask per click. The same rule can stop SAM2 from returning the table or a hand instead of the object.
- Pinned model weights. HomeBody refuses a SAM2 checkpoint whose SHA-256 differs from the configuration
  (`tracking.py`, `from_config()`). This costs one line in `segment.py`.
- A human gate on hardware. HomeBody keeps `physical_qualification` false until people test the robot. This
  matches our rule that `--backend real` runs only with an operator, and the 4-episode budget per task.

### Does not fit

- How a skill is made. HomeBody has no compile step and no "verified after N runs" rule. Steps 3 and 4 of task
  3.3 (agent writes `controller.py`, 2 unattended runs to verify) get no design from HomeBody. We design them
  ourselves.
- Photo memory ranked by map pose. Our robot does not move its base, and one camera view covers the whole
  workspace. Ranking photos by `[x, y, yaw]` gives nothing on the crane. Memory for us is text notes per task
  (what worked, what failed) and object descriptions.
- The SAM2 start point. HomeBody always gets it from the model, so it gives no method for a controller without
  AI. This is the open question of `find_objects`.
- SAMURAI tracking. It needs a GPU per frame. On the Jetson CPU, at about 4 s per mask, video tracking is too
  slow. Our `pick` takes a second look and segments again (`motion.py`, line 645), which is enough on a fixed
  table.
- Hands and grasp planning. HomeBody's grasp code is for the three-finger Dex3 with a seven-joint payload
  (`src/homebody/backends/g1/dex3.py`) and a jaw model (`src/homebody/helpers/grasp.py`). The Revo2 needs
  our own `hand_model.py`.
- Walking, balance and the room map. AMO (the walking policy), SuperOdometry, the LiDAR, navigation and
  Real2Sim reconstruction in Isaac Sim belong to stage 3, off the crane. They are out of scope for this repo.
- Compute. HomeBody runs all perception on an RTX 4090 laptop. Our real robot path runs SAM2 on the Jetson CPU.
- Stereo depth. HomeBody uses Fast-FoundationStereo on a GPU. We use the D435 depth with the error limits in
  `selftest_errors.py`. Learned stereo depth is already listed in README "Pendientes".

## Recommendation for the `find_objects` start point

Use depth clusters above the table as start points, then SAM2 with one point per cluster. Do not add a text
detector now.

How it works:

1. The service takes the depth image and keeps the points above the table plane and inside `motion.WORKSPACE`.
2. It groups the points into clusters. The center pixel of each cluster is a SAM2 start point.
3. SAM2 cuts one mask per start point, with the `choose_mask()` rule. Without the SAM2 server, the cluster
   itself is the mask.
4. The tool returns, for each object, its pixel, mask, 3D position, size, height and mean color in `data`.
5. The controller chooses the object with rules that the agent writes at compile time, for example "the green
   cylinder about 10 cm tall". The `text` argument of `find_objects` can then be a short description that the
   service matches against color and size, or the roadmap signature can change to rules in `data`.

Reasons:

- HomeBody gives no evidence for a detector, because it never needs an agent-free start point.
- Our scene is fixed: one table, known height, a workspace box. Depth above the table finds every rigid object
  in the four done-criterion scenes (`lata_vaso`, `cilindro_azul`, `recoger_mesa`, `lata_caja`).
- It adds no model. A text detector plus SAM2 on the Jetson CPU adds a second slow model per call. SAM2
  automatic mode prompts a grid of 32 × 32 points by default (`points_per_side`, upstream
  `sam2/automatic_mask_generator.py`), which is much more work than one point per cluster.
- The cost per call is about one SAM2 mask per object. On the Jetson CPU that is about 4 s per object, by the
  `start_seg.sh` number. Measure it in step 2.

Known limits, so the next step plans for them:

- Two objects that touch can become one cluster. SAM2 with the cluster center can still separate them. Test this
  in `recoger_mesa`.
- A flat sock or towel barely rises above the table. Depth clusters will miss it in laundry stage 1. At that
  point, compare a text detector (box prompt to SAM2) on the laptop GPU.
- Keep the start-point method in one function in the service, so a detector can replace it later without a
  change to the tool's result.

To decide with data, measure in step 2: time per `find_objects` call on the laptop GPU and the Jetson CPU, and
the 3D error against the simulator's true positions (limit 2 cm).
