# AM Motor Studio

A web page in which students design permanent-magnet motors for 3D printing. Choose an outer-rotor, inner-rotor or axial-flux motor, change its dimensions, see the assembly and the estimated performance change, and export the parts.

![Main window](images/window.png)

## Use it

Open `index.html` in a current web browser. There is nothing to install, no account, and no data leaves your computer. The interface is in English and Czech.

![Motor types](images/motor_types.png)

## What it does

- Checks that the motor can be assembled, wound and printed, and says what is wrong if it cannot
- Assigns three-phase tooth-coil windings and shows the winding diagram
- Estimates torque and voltage from a small magnetic field model solved for each design
- Offers finer finite-element solutions with field plots
- Exports STEP, STL and 3MF parts, a component list and all inputs

## Limits

Results are model estimates. They leave out saturation, end effects, iron loss, friction, strength, magnet retention and temperature. No motor designed with the tool has been built and measured yet. Do not power a motor on the basis of these results alone.

## Checks

The `checks` folder holds the scripts and results used to compare the torque estimate with finer solutions, including ANSYS Maxwell. Each script starts with a note on how to run it.

## Cite

The version described in the paper is [v0.42.0](https://github.com/sarpuyandiran/am-motor-studio/releases/tag/v0.42.0). Version 0.43.0 changes the layout and appearance only; the calculations are the same.

See `CITATION.cff`, or use "Cite this repository" on GitHub.

## Author

Ali Sarp Uyandiran, Department of Instrumentation and Control Engineering, Faculty of Mechanical Engineering, Czech Technical University in Prague. Supervisor: Martin Novák.

## Licence

MIT, see `LICENSE`.
