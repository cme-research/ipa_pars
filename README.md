# ipa_pars — IPA Planning and Reasoning System

A task-level (symbolic) **planning and reasoning system for the [Care-O-bot](https://www.care-o-bot.de/) service robot**, built on **ROS 1 / catkin** and the **PDDL** standard. It turns a 2D navigation map into symbolic knowledge, automatically generates a PDDL planning problem from that knowledge, solves it with a classical logic planner, and executes the resulting action sequence on the robot.

> **Status: archived research prototype (2016).** Developed at the
> [Fraunhofer Institute for Manufacturing Engineering and Automation (IPA)](https://www.ipa.fraunhofer.de/)
> by Christian Ehrmann, supervised by Richard Bormann. It targets **ROS Indigo**
> and **Care-O-bot 4**, and is preserved here as a historical snapshot. It does
> **not** build under ROS 2 as-is, and several paths/poses are hard-coded for the
> original lab setup (see [Caveats](#caveats)).

---

## Concept

The system bridges low-level robot navigation and high-level AI planning. It formalizes the world into PDDL and lets a sound, complete classical planner do the reasoning:

```
2D occupancy map
      │  (computer vision: room segmentation + tessellation)
      ▼
Static knowledge  ──┐
(rooms → square cells, centers, transitions)
                    ├─►  problem.pddl  ──┐
Dynamic knowledge ──┘  (auto-generated)  │  + domain.pddl (hand-written)
(objects, properties, goals; hand-written)                │
                                                          ▼
                                          ADP / Fast Downward logic planner
                                                          │  (sas_plan)
                                                          ▼
                                              Action sequence  ──►  Executor
                                              (move-robo-to, inspect-room, …)   │
                                                                                ▼
                                                                   Care-O-bot (move_base,
                                                                   simple_script_server)
```

---

## Packages

| Package | Lang | Role |
|---------|------|------|
| **`ipa_pars`** | — | Meta/stack package tying the others together |
| **`ipa_pars_map_analyzer`** | C++ / OpenCV | Analyzes a 2D map: room segmentation → **tessellation** into square cells → **knowledge extraction** (cell centers, transitions, navigability). Exposes everything as ROS action servers. |
| **`ipa_pars_main`** | Python | The planning core: knowledge parser, planning server, solver server, executor server, plus PDDL domain/problem examples |
| **`adp_planner`** | C++ (external) | catkin wrapper around the external **ADP planner** (Mark Roberts, Univ. of Edinburgh). Downloads and builds it from a tarball. Currently `CATKIN_IGNORE`'d. |
| **`map_analyzer`** | C++ | Older standalone map-analysis experiments (superseded by `ipa_pars_map_analyzer`) |
| **`planning_demo`** | Python | Gazebo/RViz demo: box models, URDF, launch files for a fetch-and-carry scenario |

---

## Architecture

### Map analysis (`ipa_pars_map_analyzer`)

Three chained action servers plus a YAML exporter, started by `ros/launch/ipa_pars_map_analyzer_server.launch`:

1. **`ipa_pars_map_analyzer_server`** — top-level orchestrator (`ParsMapAnalyzer.action`)
2. **`ipa_pars_map_tesselation_server`** — segments rooms (via `ipa_room_segmentation`) and tessellates each into small square cells (`ParsMapTesselation.action`)
3. **`ipa_pars_map_knowledge_extractor_server`** — derives per-cell `SquareInformation` (center point, label, transitions, intervisibility, navigability) (`ParsMapKnowledge.action`)
4. **`knowledge_to_yaml.py`** — serializes the result to `static-knowledge-base.yaml` (`KnowledgeToYaml.srv`)

### Planning core (`ipa_pars_main`)

Four cooperating Python action servers. `planning_server.py` is the top-level coordinator that drives the others in a **plan → execute → replan** loop:

| Node | Action | Responsibility |
|------|--------|----------------|
| `planning_server.py` | `LogicPlan.action` | Entry point. Reads knowledge YAML, then loops: parse knowledge → solve → execute, replanning until success |
| `knowledge_parser_server.py` | `KnowledgeParser.action` | Generates `problem.pddl` from static + dynamic knowledge (objects → `(at …)` facts, cells → `(trans …)` facts) |
| `planning_solver_server.py` | `PlanSolver.action` | Runs the planner: `translate.bash` → `preprocess.bash` → `fast-downward.bash`, reads back `sas_plan` |
| `planning_executor_server.py` | `PlanExecutor.action` | Maps each plan action to robot behavior — e.g. `move-robo-to` → `move_base` / `simple_script_server`. Updates dynamic knowledge and flags replanning |

### Knowledge representation

**Static knowledge** (auto-generated from the map) — navigable cells and their connectivity:

```yaml
location-data:
- center: {X: 450, Y: 47, Z: 0}
  name: room-9-square-3
  transitions: [room-9-square-2, room-9-square-4, room-9-square-7]
```

**Dynamic knowledge** (hand-written) — objects, properties, and relationships:

```yaml
object-data:
- center: {X: 500, Y: 600, Z: 1}
  name: the-cake
  properties: [portable]
```

The **domain file** (`domain.pddl`) is always hand-written per task. Two example tasks ship in `ipa_pars_main/examples/`:

- **Room cleaning** — inspect rooms, detect dirt/trash bins, vacuum dirt, empty bins, verify cleaning (`cob-test-domain-01`)
- **Fetch-and-carry** — bring `the-cake` to `the-boss` across a tessellated map (the resolved `examples/problem.pddl`)

---

## ROS interfaces

### Actions

| Action | Package | Goal → Result |
|--------|---------|---------------|
| `ParsMapAnalyzer` | map_analyzer | map + resolution + origin + radius → `static_knowledge` (String) |
| `ParsMapTesselation` | map_analyzer | map → tessellated map + cell `labels` |
| `ParsMapKnowledge` | map_analyzer | map → `SquareInformation[]` |
| `LogicPlan` | main | `goal_type, what, where` → `success` |
| `KnowledgeParser` | main | static + dynamic knowledge → `problem_pddl, domain_pddl` |
| `PlanSolver` | main | `problem, domain` → `success, action_list[]` |
| `PlanExecutor` | main | `action_list[], static + dynamic knowledge` → updated `dynamic_knowledge, replanning, success` |

### Services

- `KnowledgeToYaml.srv` — `SquareInformation[]` → success/error (map_analyzer)
- `PlanData.srv` — goal/room/domain data → answer (main)

### Messages

- `SquareInformation.msg` — `center, label, transitions[], intervisibility[], navigable`

---

## Building (ROS Indigo / catkin)

```bash
# In a catkin workspace
cd ~/catkin_ws/src
# place this repo here, then:
cd ~/catkin_ws
catkin_make            # or catkin build
source devel/setup.bash
```

**External dependencies:** `ipa_room_segmentation` (IPA), `cob_srvs` / `simple_script_server` / `move_base` (Care-O-bot stack), OpenCV, and the ADP planner (built via `adp_planner`; see its `Readme.md` — needs `gcc/g++-4.8-multilib`).

> `adp_planner` carries a `CATKIN_IGNORE`; remove it to build the planner wrapper.

---

## Running

### 1. Generate static knowledge from a map

```bash
# Configure the map + algorithm in:
#   ipa_pars_map_analyzer/ros/launch/ipa_pars_map_analyzer_server_params.yaml
roslaunch ipa_pars_map_analyzer ipa_pars_map_analyzer_server.launch
roslaunch ipa_pars_map_analyzer ipa_pars_map_analyzer_client.launch
# → writes ~/.ros/ipa_pars/knowledge/static-knowledge-base.yaml
```

### 2. Write dynamic knowledge and a domain file by hand

Edit `~/.ros/ipa_pars/knowledge/dynamic-knowledge-base.yaml` and a `domain.pddl`
describing the actions the robot can perform.

### 3. Run a planning task

```bash
roslaunch ipa_pars_main planning_server.launch
# starts planning_server / planning_solver_server /
#          planning_executor_server / knowledge_parser_server
# then send a goal, e.g. via:
roslaunch ipa_pars_main planning_client.launch
```

### Component tests

```bash
roslaunch ipa_pars_main test_knowledge_parser.launch
roslaunch ipa_pars_main test_planning_solver.launch
roslaunch ipa_pars_main test_planning_executor.launch
```

---

## Repository layout

```
ipa_pars/
├── ipa_pars/                # meta-package (stack manifest)
├── ipa_pars_main/           # planning core (Python)
│   ├── ros/src/             # planning_server, solver, executor, knowledge_parser
│   ├── action/ srv/         # ROS interface definitions
│   ├── knowledge/           # example static/dynamic knowledge YAML
│   ├── examples/            # PDDL domain/problem pairs (roomcleaning, fetch-carry)
│   └── launch/              # test + bringup launch files
├── ipa_pars_map_analyzer/   # map → knowledge pipeline (C++/OpenCV)
│   ├── ros/src/             # analyzer / tesselation / knowledge-extractor servers
│   ├── action/ msg/ srv/    # interfaces
│   └── common/files/        # test maps
├── adp_planner/             # external ADP logic-planner wrapper (CATKIN_IGNORE'd)
├── map_analyzer/            # older standalone map experiments
└── planning_demo/           # Gazebo/RViz fetch-and-carry demo
```

---

## Caveats

This is a 2016 research artifact, not maintained software. Notable rough edges:

- **ROS 1 (Indigo) / catkin** — uses `rospy`/`actionlib`, Python 2 (`print` statements), and XML `.launch` files. Will not build under ROS 2 without a port.
- **Hard-coded paths** — `planning_solver_server.py` invokes the planner via absolute paths like `~/git/catkin_ws/src/ipa_pars/adp_planner/scripts/*.bash`; `planning_executor_server.py` contains hard-coded `move_base` poses and a hard-coded Gazebo model path (`/home/cme-intel/...`) for the original lab environment.
- **Tight coupling to the Care-O-bot stack** — depends on `simple_script_server`, `cob_srvs`, `move_base`, and `ipa_room_segmentation`.
- **Knowledge files live under `~/.ros/ipa_pars/`** at runtime; generated PDDL is written to `ipa_pars/pddl/`.

---

## Background

PDDL-based classical planning combined with map-derived symbolic knowledge — the
"formalize the world, let a sound planner reason" pattern this project implements —
remains an active research direction. Modern neuro-symbolic work pairs exactly this
kind of pipeline with LLMs that translate natural language into PDDL and explain the
resulting plans, while classical planners (Fast Downward, LAMA, ADP) still provide the
soundness and efficiency guarantees the formalization step needs.

## License

LGPL v3 — see [`LICENSE.txt`](LICENSE.txt). Copyright © 2016 Fraunhofer IPA.
