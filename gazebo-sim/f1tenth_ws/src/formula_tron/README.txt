================================================================================

   FORMULA-TRON - REAL CAR CONTROL

================================================================================


QUICK START
-----------

1. RUN:
   cd /home/f1tenth1/workspaces/gr6_ws/src/formula_tron
   ./RUN.sh

   (The script now handles building, setup, and launching automatically)


CONTROLS
--------
W = Forward
S = Reverse
A = Left
D = Right
SPACE = EMERGENCY STOP


FOLDER STRUCTURE
----------------
gr6_ws/
├── src/
│   └── formula_tron/         ← This package
│       ├── CMakeLists.txt
│       ├── package.xml
│       ├── RUN.sh            ← THE ONLY SCRIPT YOU NEED
│       ├── launch/
│       │   └── start.launch.py
│       └── formula_tron/     ← Python files
│           ├── control_gui.py
│           └── vision_controller.py
├── build/
└── install/


TROUBLESHOOTING
---------------

Camera not working:
→ Check USB connection
→ Run: ros2 topic list | grep camera

VESC not working:
→ Check if bringup is running: ros2 node list | grep vesc

================================================================================
