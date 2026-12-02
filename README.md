# MediGuard: a fail-closed safety gate for a simulated pharmacy robot

**Status: work in progress, stage 1 of 4. Simulation only. Not for medical use.**

## What this project is
A pharmacy robot should only hand out a medicine if a checker has approved it. MediGuard is that checker. It is a ROS 2 service that decides, from fixed rules and a graph database, whether a request is **approved** (and which shelf box to pick) or **blocked** (with a reason).

Planned stages: (1) the checker, (2) a simulated UR5e arm picking from a shelf in Webots, (3) camera-based box identification, (4) experiments with injected faults.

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

## Data status (important)
- 16 drugs: 12 stocked in boxes, 4 that a patient may already be taking.
- 15 listed interactions, **drafted from general knowledge**. Only **4 have a recorded source** (the Plavix and phenelzine/dextromethorphan labels); the other 11 are unverified.
- **No pair is recorded as reviewed-clear yet**, so any patient on another medicine is currently refused. This is safe but not very useful. Reviewing pairs, with sources, is the next data task.

## Limitations
- The tests check that the code follows its rules, **not that the rules are medically right or complete**.
- A drug pair missing from the data is treated as "unknown", but a listed rule may still be wrong. Not reviewed by a pharmacist or clinician.
- No dosage, age, kidney function or other patient factors.
- No robot or camera yet.

## AI assistance
The code was written with an AI assistant (Claude). I ran, tested and debugged it on my own machine.

## Run it
Tested on WSL2 Ubuntu 22.04 with ROS 2 Humble and Docker.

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

## Layout
- `src/mediguard_interfaces`: the service definition
- `src/mediguard_knowledge/mediguard_knowledge/safety.py`: the decision rules (no ROS imports)
- `.../graph.py`: Neo4j seeding and loading
- `.../service_node.py`: the ROS 2 service
- `src/mediguard_knowledge/data/catalog.json`: drugs, interactions and sources
- `src/mediguard_knowledge/test`: tests
