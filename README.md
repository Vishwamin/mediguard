# MediGuard (work in progress)

Simulation only. Not for any real medical use.

Stage 1: fail-closed `/verify_prescription` service. No robot yet. Run on WSL2 Ubuntu 22.04. Run on WSL2 Ubuntu 22.04. Run on WSL2 Ubuntu 22.04. Run on WSL2 Ubuntu 22.04.

**Data status:** 4 of 15 listed interactions have a recorded source; the rest
are unverified. Pairs with no listed interaction and no review record are blocked.
No pair is recorded as reviewed-clear yet.

**AI assistance:** the code was written with an AI assistant (Claude).
I ran and tested it on my own machine.

## Test the logic (no ROS or database needed)
    cd src/mediguard_knowledge && python3 -m pytest -q

## Run on Ubuntu 22.04 with ROS 2 Humble (from the workspace root)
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
