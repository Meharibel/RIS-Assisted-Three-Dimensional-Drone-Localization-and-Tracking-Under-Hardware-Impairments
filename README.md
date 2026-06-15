# RIS-Assisted Three-Dimensional Drone Localization and Tracking Under Hardware Impairments

MATLAB research archive for the IEEE Access paper:

> M. Meles, A. Rajasekaran, L. Mela, and R. Jantti,  
> "RIS-Assisted Three-Dimensional Drone Localization and Tracking Under Hardware Impairments,"  
> *IEEE Access*, vol. 12, pp. 81348-81361, 2024.  
> DOI: [10.1109/ACCESS.2024.3411309](https://doi.org/10.1109/ACCESS.2024.3411309)

[Aalto research record](https://research.aalto.fi/en/publications/ris-assisted-three-dimensional-drone-localization-and-tracking-un/)

## Repository Contents

- `matlab/La_V2.m`: preserved main MATLAB script.
- `matlab/RIS_Assisted_Positioning.m`: updated parameter-sweep, plotting, and
  EKF entry point.
- `matlab/original/RIS_Assisted_Positioning_original.m`: untouched supplied
  PN-oriented source script.
- `matlab/GPS1R2.mat`: original GPS data supplied with the script.
- `matlab/Drone_Trajectory.mat`: 100-point 3D drone trajectory used by the script.
- `matlab/lineXline.m`: external line-intersection dependency.
- `data/publication-workspaces/`: final four-case RIS-size and PN workspaces.
- `results/source/fig/`: original editable MATLAB figures.
- `results/source/mat/`: saved MATLAB experiment workspaces.
- `results/source/eps/`: original vector exports.
- `results/generated-from-code/`: MATLAB-generated FIG, EPS, and PNG outputs.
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

## Updated MATLAB-Generated Results

The updated code reproduces the author-saved MATLAB curves and adds a
six-state EKF after 3D ray-intersection positioning.

### Radiation Patterns

![MATLAB radiation contours](results/generated-from-code/Figure_04_Radiation_Contours.png)

### AOD PDFs and Box Errors

![MATLAB AOD PDFs](results/generated-from-code/Figure_05_Sweeping_AOD_PDF.png)

![MATLAB AOD boxplots](results/generated-from-code/Figure_08_AOD_Boxplots.png)

### Parameter Sweeps

![MATLAB beam-sweeping ECDF](results/generated-from-code/Figure_10_Beam_Sweeping_ECDF.png)

![MATLAB RIS impairment ECDFs](results/generated-from-code/Figures_11_12_RIS_Impairment_ECDFs.png)

### EKF Tracking

![MATLAB positioning and EKF tracking](results/generated-from-code/Figure_13_Positioning_and_EKF_Tracking.png)

## Main Processing Flow

1. Load the measured GPS data and stored 3D drone trajectory.
2. Define the SISO BS, two RIS locations, carrier frequency, noise, and array parameters.
3. Calculate BS-to-RIS and RIS-to-drone azimuth/elevation angles.
4. Perform exhaustive RIS beam sweeping in azimuth and elevation.
5. Select the beam with maximum received signal power for each RIS.
6. Form two 3D rays from the RIS locations and estimated departure angles.
7. Estimate drone position with `lineXline`.
8. Evaluate coordinate and 3D positioning errors using empirical CDFs.

The updated workflow also feeds the estimated 3D positions into an EKF using
the archived constant-velocity tracking parameters. See
[CODE_FLOW.md](docs/CODE_FLOW.md) for details.

## Running

To regenerate all figures immediately from the author-saved workspaces and
compute the EKF result:

```matlab
cd('matlab')
RIS_Assisted_Positioning("archive")
```

To rerun the complete stochastic exhaustive-search experiments:

```matlab
RIS_Assisted_Positioning("simulate")
```

The simulation mode evaluates these independent sweeps while keeping all
other baseline parameters fixed:

```matlab
beamStepDeg  = [1, 2, 3];
risSide      = [8, 10, 12, 20];
downTiltDeg  = [0, 5, 10];
phaseNoiseDeg = [0, 2, 4, 6];
isdMeters    = [60, 100, 140];
```

The leading zero in the PN list is the paper's "without PN" baseline. The
number of RIS units remains two, as in the supplied code and paper, but the
shared simulator supports any `numRIS >= 2`.

### Preserved Script

Open MATLAB, change to the `matlab` directory, and run:

```matlab
La_V2
```

The script is computationally intensive because it performs nested exhaustive
beam sweeps for every drone position and RIS.

The earlier supplied `La_V2.m` is preserved exactly. Its active experiment selection has
two RIS-size cases (`el = [10 12]`), while a later post-processing loop requests
three cases. The active phase-noise perturbation is also commented out. These
research-snapshot details are documented in
[PAPER_CROSSCHECK.md](docs/PAPER_CROSSCHECK.md); they were not silently changed.

## Requirements

- MATLAB
- Statistics and Machine Learning Toolbox for `ecdf`

## Preservation Statement

The supplied original `.m` and `.mat` files were copied without changing variable
names, numerical values, functions, random-number behavior, or plotting
instructions. The updated workflow is stored in separate files. Automated
comparison confirms zero coordinate difference between the regenerated
publication curves and their original MATLAB FIG sources. The new EKF curves
are clearly labeled and are not presented as the paper's UKF curves. See
[PRESERVATION.md](docs/PRESERVATION.md).

## Citation

Citation metadata is available in [`CITATION.cff`](CITATION.cff).

## License

The paper and published-reference crops are available under
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), as stated by the
Aalto research record. No separate software license is asserted for the
archived MATLAB code.
