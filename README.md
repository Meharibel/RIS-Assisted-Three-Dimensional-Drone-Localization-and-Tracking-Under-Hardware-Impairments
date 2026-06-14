# RIS-Assisted Three-Dimensional Drone Localization and Tracking Under Hardware Impairments

MATLAB research archive for the IEEE Access paper:

> M. Meles, A. Rajasekaran, L. Mela, and R. Jantti,  
> "RIS-Assisted Three-Dimensional Drone Localization and Tracking Under Hardware Impairments,"  
> *IEEE Access*, vol. 12, pp. 81348-81361, 2024.  
> DOI: [10.1109/ACCESS.2024.3411309](https://doi.org/10.1109/ACCESS.2024.3411309)

[Aalto research record](https://research.aalto.fi/en/publications/ris-assisted-three-dimensional-drone-localization-and-tracking-un/)

## Repository Contents

- `matlab/La_V2.m`: preserved main MATLAB script.
- `matlab/GPS1R2.mat`: original GPS data supplied with the script.
- `matlab/Drone_Trajectory.mat`: 100-point 3D drone trajectory used by the script.
- `matlab/lineXline.m`: external line-intersection dependency.
- `results/source/fig/`: original editable MATLAB figures.
- `results/source/mat/`: saved MATLAB experiment workspaces.
- `results/source/eps/`: original vector exports.
- `results/figures/`: PNG files exported directly from the original `.fig` files.
- `results/published-reference/`: exact raster crops from the CC BY published paper.
- `docs/`: code-flow, preservation, and paper cross-check notes.

## Published Results

The panels below are exact crops from the author-supplied published PDF. No
curve, value, label, or legend was recreated or AI-edited.

### Beam-Sweeping Resolution

![Published Figure 10](results/published-reference/figure-10-sweeping-step.png)

### RIS Elements and BS Beam Tilt

![Published Figure 11](results/published-reference/figure-11-elements-and-tilt.png)

### RIS Phase Noise and Inter-Site Distance

![Published Figure 12](results/published-reference/figure-12-pn-and-isd.png)

### 3D Positioning and UKF Tracking

![Published Figure 13](results/published-reference/figure-13-positioning-and-tracking.png)

## Main Processing Flow

1. Load the measured GPS data and stored 3D drone trajectory.
2. Define the SISO BS, two RIS locations, carrier frequency, noise, and array parameters.
3. Calculate BS-to-RIS and RIS-to-drone azimuth/elevation angles.
4. Perform exhaustive RIS beam sweeping in azimuth and elevation.
5. Select the beam with maximum received signal power for each RIS.
6. Form two 3D rays from the RIS locations and estimated departure angles.
7. Estimate drone position with `lineXline`.
8. Evaluate coordinate and 3D positioning errors using empirical CDFs.

The paper subsequently uses the estimated 3D positions as measurements for
UKF tracking. See [CODE_FLOW.md](docs/CODE_FLOW.md) for details.

## Running the Preserved Script

Open MATLAB, change to the `matlab` directory, and run:

```matlab
La_V2
```

The script is computationally intensive because it performs nested exhaustive
beam sweeps for every drone position and RIS.

The supplied script is preserved exactly. Its active experiment selection has
two RIS-size cases (`el = [10 12]`), while a later post-processing loop requests
three cases. The active phase-noise perturbation is also commented out. These
research-snapshot details are documented in
[PAPER_CROSSCHECK.md](docs/PAPER_CROSSCHECK.md); they were not silently changed.

## Requirements

- MATLAB
- Statistics and Machine Learning Toolbox for `ecdf`

## Preservation Statement

The supplied `.m` and `.mat` files were copied without changing variable
names, numerical values, functions, random-number behavior, or plotting
instructions. The PNG previews were exported directly from the original
MATLAB `.fig` files. See [PRESERVATION.md](docs/PRESERVATION.md).

## Citation

Citation metadata is available in [`CITATION.cff`](CITATION.cff).

## License

The paper and published-reference crops are available under
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), as stated by the
Aalto research record. No separate software license is asserted for the
archived MATLAB code.
