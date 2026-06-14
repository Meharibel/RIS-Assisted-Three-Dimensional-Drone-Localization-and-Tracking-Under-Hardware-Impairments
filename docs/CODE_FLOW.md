# Code Flow

## Entry Point

`matlab/La_V2.m` is a MATLAB script with four local helper functions:

- `calculateAngles`
- `calculateAngles_RD`
- `BS_RIS`
- `RIS_Receiver`
- `computePhaseShiftMatrix`

It also calls the external dependency `lineXline.m`.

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

The final section plots:

- Actual and estimated coordinates.
- Per-axis empirical error CDFs.
- Actual and estimated 3D trajectories.
- The empirical CDF of 3D positioning error.

## Tracking Relationship

The paper uses estimated 3D positions as the UKF measurement model. The
supplied `La_V2.m` snapshot ends after localization and positioning-error
evaluation; it does not invoke a UKF routine directly. Original UKF result
figures are preserved in `results/source/fig/`.
