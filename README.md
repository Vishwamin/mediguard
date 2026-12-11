# MediGuard: a fail-closed safety gate for a simulated pharmacy robot

**Status: work in progress. Stage 1 (safety checker) and stage 2 (simulated arm, planning, pick-and-place) work; stages 3 and 4 are not built yet. Simulation only. Not for medical use.**

## What this project is
A pharmacy robot should only hand out a medicine if a checker has approved it. MediGuard is that checker. It is a ROS 2 service that decides, from fixed rules and a graph database, whether a request is **approved** (and which shelf box to pick) or **blocked** (with a reason).

Stages: (1) the checker, **done**; (2) a simulated UR5e arm picking from a shelf in Webots with collision-aware planning, **done for the pick-and-place cycle**; (3) camera-based box identification with AprilTags and a scan-before-place check, **not started**; (4) experiments with injected faults and the final metrics, **not started**.

The robot part is not yet connected to the checker: today the arm is told which box to pick by hand.

## Why not an AI chatbot for the decision?
A language model can state wrong medical facts confidently. Here the decision comes from explicit rules and stored data that can be inspected and tested. This gives repeatable answers, but they are only as correct as the data.

## How a request is decided
Input: symptom, medicines the patient already takes, allergies, and whether that history was confirmed.

The request is **blocked** if any of these holds:
- the history is not confirmed
- a medicine or allergy is not in the database
- the database cannot be read (**fail-closed**: not being able to check never counts as safe)
- no stocked drug treats the symptom
- every candidate drug has an allergy, a duplicate-class, or an interaction conflict
- a candidate and a current medicine have **no listed interaction and no record of having been reviewed** (strict mode)

Otherwise it returns the first safe candidate: `approved`, box ID and AprilTag ID.

## Current results
| Check | Result |
|---|---|
| Logic tests (pytest, no ROS needed) | 42 passed |
| Warfarin patient with joint pain | Blocked: bleeding-risk reasons |
| Fever, no other medicines | Approved: paracetamol, BOX_01 |
| Neo4j stopped | Blocked: `knowledge base unavailable` |
| Neo4j restarted | Approved again, without restarting the service |
| Heartburn while taking loratadine | Blocked: pair never reviewed |
| Planning check, all 12 shelf slots (`suction_pick.py reach`) | 12/12: collision-free approach, straight push to the box face, and a reachable pose over the chute |
| One full pick-and-place of BOX_02 (`suction_pick.py pick 2`) | Box ended inside the chute; 23.8 s. **A single run, not a success rate.** |

## Data status (important)
- 16 drugs: 12 stocked in boxes, 4 that a patient may already be taking.
- 15 listed interactions, **drafted from general knowledge**. **12 have a recorded source**; the other 3 are marked unverified. Having a source is not the same as a clinician having reviewed the entry.
- **No pair is recorded as reviewed-clear yet**, so any patient on another medicine is currently refused. This is safe but not very useful. Reviewing pairs, with sources, is the next data task.

## Limitations
- The tests check that the code follows its rules, **not that the rules are medically right or complete**.
- A drug pair missing from the data is treated as "unknown", but a listed rule may still be wrong. Not reviewed by a pharmacist or clinician.
- No dosage, age, kidney function or other patient factors.
- **The suction gripper is simulated.** A Webots supervisor attaches a box to the suction cup when the cup is within 2 cm and about 11 degrees of the box's front face, and releases it on command. There is no suction physics, so the results say nothing about real vacuum grasping. (A 3-finger Robotiq gripper was tried first and dropped: it could not hold the small boxes reliably in simulation.)
- Only one pick-and-place has been run so far. Success rate and average cycle time over many trials are not measured yet.
- No camera, AprilTag detection, scan-before-place check or fault injection yet; box positions come from the world file.
- The drug list is 16 drugs, far smaller than a real pharmacy.

## AI assistance
The code was written with an AI assistant (Claude). I ran, tested and debugged it on my own machine; the planning and pick results above come from my own runs.

## Run it
Tested on WSL2 Ubuntu 22.04 with ROS 2 Humble, Docker, Webots R2025a and the `webots_ros2` and MoveIt 2 apt packages.

Test the logic only (no ROS or database needed):

    cd src/mediguard_knowledge && python3 -m pytest -q

Full service, from the workspace root:

    export NEO4J_PASSWORD='choose-8-or-more-chars'
    docker compose up -d                 # wait about 30 s
    python3 -m pip install 'neo4j>=5,<6'
    source /opt/ros/humble/setup.bash
    colcon build && source install/setup.bash
    ros2 run mediguard_knowledge seed_graph src/mediguard_knowledge/data/catalog.json
    ros2 run mediguard_knowledge verify_service

In a second terminal (source both setup files):

    ros2 service call /verify_prescription mediguard_interfaces/srv/VerifyPrescription \
      "{symptom: joint_pain, active_medications: [warfarin], allergies: [], history_confirmed: true}"

Expected: `approved=False` with bleeding-risk reasons.

### Stage 2: simulated arm and pick-and-place
`tools/env.sh` sets up the environment (it also includes a small patch so Webots runs under WSL2). Terminal 1:

    source ~/mediguard_ws/tools/env.sh
    colcon build --packages-select mediguard_simulation && source install/setup.bash
    ros2 launch mediguard_simulation mediguard_moveit_launch.py

Terminal 2, once the arm appears in Webots:

    source ~/mediguard_ws/tools/env.sh
    python3 tools/setup_scene.py             # shelf, boxes and chute into MoveIt's planning scene
    python3 tools/suction_pick.py reach      # planning-only check of all 12 slots, no motion
    python3 tools/suction_pick.py pick 2     # full cycle for BOX_02

Before relaunching, run `bash tools/stop_all.sh`: an old Webots left running blocks the port and nothing connects.

How the pick works: MoveIt plans a collision-checked path to a point 10 cm in front of the box, a straight Cartesian push brings the cup to the box face, the supervisor attaches the box, the arm lifts and retreats in a straight line, carries the box over the chute and releases it. IK solutions are seeded and unwrapped so the same posture family is reused, which made the straight pushes reproducible (an earlier version failed on about a third of the slots because of random joint-angle choices).

## Layout
- `src/mediguard_interfaces`: the service definition
- `src/mediguard_knowledge/mediguard_knowledge/safety.py`: the decision rules (no ROS imports)
- `.../graph.py`: Neo4j seeding and loading
- `.../service_node.py`: the ROS 2 service
- `src/mediguard_knowledge/data/catalog.json`: drugs, interactions and sources
- `src/mediguard_knowledge/test`: tests
- `src/mediguard_simulation`: Webots world generator and world, UR5e with suction cup, launch files, `suction_supervisor` node
- `tools/suction_pick.py`: reachability check and pick-and-place; `tools/setup_scene.py`: MoveIt collision scene
- `tools/reach_*.py`, `tools/pick_one.py`, `reach_*_results.csv`: earlier experiments with the 3-finger gripper, kept for the record

The UR5e description, controller and MoveIt configuration are adapted from the `webots_ros2_universal_robot` package (Apache 2.0, Cyberbotics).
