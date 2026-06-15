# Code Flow

## Entry Point

`matlab/La_V2.m` is a MATLAB script with four local helper functions:

- `calculateAngles`
- `calculateAngles_RD`
- `BS_RIS`
- `RIS_Receiver`
- `computePhaseShiftMatrix`

It also calls the external dependency `lineXline.m`.

`matlab/RIS_Assisted_Positioning.m` is the updated entry point. It has two
execution modes:

- `"archive"` loads the final author workspaces and regenerates all requested
  figures without introducing a new random realization.
- `"simulate"` executes the exhaustive beam search for each independent
  parameter sweep.

## Data Inputs

The script loads:

- `GPS1R2.mat`, containing `x` with size `280 x 3`.
- `Drone_Trajectory.mat`, containing `Drone_Trajectory` with size `100 x 3`.

The loaded GPS variable is retained as part of the original workspace, while
the active localization loop uses `Drone_Trajectory`.

## Active Parameters

The preserved script currently defines:

| Parameter | Value |
| --- | --- |
| Transmit array | `Nx = 1`, `Ny = 1` |
| Carrier frequency | `fc = 3.5e9` Hz |
| Bandwidth | `BW = 40e6` Hz |
| Noise figure | `NF = 8` dB |
| Samples | `Nsampling = 20` |
| BS location | `[50, 0, 3]` m |
| RIS locations | `[20, 100, 3]` and `[80, 100, 3]` m |
| Active RIS side lengths | `el = [10 12]` |
| Azimuth sweep | 180 points over 0-360 degrees |
| Elevation sweep | 45 points over 0-90 degrees |

The updated workflow keeps the supplied `RIS_Assisted_Positioning.m` values:

| Parameter | Value |
| --- | --- |
| Transmit power | `Pt = 0.001` |
| Carrier frequency | `fc = 3.5e9` Hz |
| Bandwidth | `BW = 40e6` Hz |
| Noise figure | `NF = 8` dB |
| Samples | `Nsampling = 20` |
| Baseline RIS | `10x10` |
| Baseline RIS ISD | `60 m` |
| Number of RIS units | `2` |

Only one parameter changes in each experiment:

- Beam-sweeping increment: `[1, 2, 3]` degrees.
- RIS dimensions: `[8x8, 10x10, 12x12, 20x20]`.
- BS down-tilt: `[0, 5, 10]` degrees.
- RIS phase noise: `[0, 2, 4, 6]` degrees.
- RIS inter-site distance: `[60, 100, 140]` m.

## Localization Pipeline

For each selected RIS size and each of the two RIS units:

1. Calculate the known BS-to-RIS angles.
2. Build the BS-to-RIS steering vector.
3. Calculate the true RIS-to-drone angles for each trajectory point.
4. Calculate path loss, received power, noise power, and SNR.
5. Generate complex random signal and noise samples.
6. Sweep candidate azimuth and elevation angles.
7. Retain the candidate producing maximum received signal power.

The estimated azimuth and elevation from each RIS are converted to unit
direction vectors. `lineXline` finds the least-squares intersection of the two
3D rays, producing the position estimate `X_s`.

## Evaluation

The updated plotting stage produces:

- BS radiation contours for the three down-tilt values.
- Azimuth and elevation error PDFs for the three sweeping increments.
- First- and second-RIS azimuth/elevation boxplots.
- Beam-sweeping, RIS-size, down-tilt, PN, and ISD error ECDFs.
- Actual, positioned, and EKF-tracked 3D trajectories.
- Positioning and EKF 3D-error ECDFs with and without `PN=4` degrees.

## EKF Tracking

The requested EKF uses the archived six-state constant-velocity setup:

```matlab
state = [x, y, z, vx, vy, vz]';
dt = 0.5;
Q = diag([0.01,10.01,0.01,0.01,0.01,0.01].^2);
R = diag([0.02,0.00002,0.02].^2);
P0 = 0.01*eye(6);
x0 = [14,27,11,7,3,4]';
```

The position observation is linear, so the implemented EKF is numerically
equivalent to a conventional Kalman filter for this model. The final paper
reports UKF tracking; those original UKF figures remain preserved separately.
