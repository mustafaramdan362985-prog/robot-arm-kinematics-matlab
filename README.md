# Robot arm kinematics and workspace in MATLAB

Three MATLAB scripts I wrote while working on a robot arm: the Denavit-Hartenberg model, forward kinematics and the reachable workspace.

## Files

### `Robot_Workspace.m`
Builds a 3-DOF arm with the Robotics System Toolbox (`Link`, `SerialLink`) from three link lengths, L1 = 111 mm, L2 = 210 mm and L3 = 210 mm, with the first joint rotated by pi/2. It samples 30,000 random joint configurations between -180 and 180 degrees, runs forward kinematics (`fkine`) on each, collects the end-effector position and plots the result as a 3D point cloud, with the arm drawn at the zero configuration.

### `Robot_Workspace_1.m`
The same three-link model, sampled on a regular grid instead: 40 values per joint over -pi to pi, so 64,000 configurations, forward kinematics with `fkine`, end-effector position with `transl`, and a `scatter3` cloud coloured by height. It also prints the DH table with `robot.display()`.

### `robot_dh_kinematics.m`
A symbolic derivation with the Symbolic Math Toolbox. It builds the standard DH transformation matrix, creates the five link transforms T1 to T5, multiplies them into the total transform T_0_5 and simplifies it. It then substitutes link lengths in centimetres (L1 = 10.25, L2 = 9, L3 = 9, L5 = 6.25), evaluates the end-effector position at the zero configuration, prints the numeric matrix and draws the base, the end effector and the line between them.

## Requirements

- MATLAB
- Robotics System Toolbox (for `Link`, `SerialLink`, `fkine`, `transl`)
- Symbolic Math Toolbox (for `robot_dh_kinematics.m`)

## Notes

Link lengths and joint limits in these scripts are the values for the arm I was modelling. Change the L values at the top of each file to run them on a different arm.
