import os

# PLANNER_TYPE=simple: straight lines in joint space, no collision checks (the OMPL planner's collision model
# is not this arm's yet: dora-moveit's SimpleFK).
if os.environ.get("PLANNER_TYPE", "simple").lower() == "simple":
    from dora_moveit.motion_planner.planner_simple_op import main
else:
    from dora_moveit.motion_planner.planner_ompl_with_collision_op import main

main()
