# Mobile Manipulation Capstone — Modern Robotics Specialization

Capstone project of the **Modern Robotics Specialization** (Northwestern University, Coursera): pick-and-place mobile manipulation with a KUKA youBot in CoppeliaSim — generating a reference trajectory for the mobile base plus 5-DOF arm, and tracking it with feedforward-plus-PI control.

## What the project does

The youBot must drive to a cube, grasp it, carry it to a goal configuration, and release it. The solution is organized in the three milestones of the capstone:

1. **Kinematics simulator** (`milestone_01`): forward simulation of the chassis + arm using odometry of the mecanum wheels and joint integration, with speed limits.
2. **Reference trajectory generation** (`milestone_02`): end-effector trajectory through the eight pick-and-place segments (standoff, grasp, lift, transport, place), using screw-motion interpolation (`ScrewTrajectory` / Cartesian trajectory) from the `modern_robotics` library.
3. **Feedback control** (`milestone_03`): feedforward-plus-PI controller on SE(3) error, with joint-speed limits and singularity avoidance via damped pseudoinverse (`np.linalg.pinv` with tolerance).

The implementation wraps the milestones in a `youBot` class (`code/youBotClass.py`), with a test per function to ease debugging. Joint-limit avoidance was implemented but left commented out after testing.

## Results

Three scenarios are documented under `Results/`, each with the CoppeliaSim scene animation, end-effector error plot (`Xerror`), and control log:

- **`best/`** — tuned gains, small steady-state error
- **`overshoot/`** — higher gains, visible overshoot for comparison
- **`newTask/`** — new initial cube position, same pipeline

![Best scenario](Results/best/best_mp4.gif)

## How to run

- Python 3.7, NumPy, and the [`modern_robotics`](https://github.com/NxRLab/ModernRobotics) Python library
- CoppeliaSim with the youBot scene from the capstone instructions; the generated `control.csv` (13-vector: chassis wheel speeds, arm joint speeds, gripper state per timestep) is replayed in the simulator

```bash
pip install numpy modern_robotics
python code/youBotClass.py   # generates trajectory + control.csv
```

## Author

**Ricardo Paschoeto** — Electronic & Computer Engineer; machine learning and instrumentation & control for safety-critical industrial systems.
[LinkedIn](https://www.linkedin.com/in/ricardo-paschoeto-719a9824/) · [GitHub](https://github.com/ricardpaschoeto)
