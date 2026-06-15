# Preservation Record

## Unchanged Research Files

The following supplied files were copied byte-for-byte:

- `La_V2.m`
- `original/RIS_Assisted_Positioning_original.m`
- `GPS1R2.mat`
- `Drone_Trajectory.mat`
- `lineXline.m`

Original MATLAB result workspaces, `.fig` files, and EPS exports were also
copied without modification.

## Plot Handling

- `results/source/fig/` contains the editable MATLAB figures.
- `results/source/eps/` contains the original vector exports.
- `results/figures/` contains direct MATLAB `exportgraphics` exports.
- `results/published-reference/` contains crops from the author-supplied
  published PDF under its CC BY license.

No curves were regenerated with AI, redrawn, smoothed, or numerically altered.

The final four-case workspaces for `[8,10,12,20]` RIS side lengths and
`[0,2,4,6]` degree PN are preserved byte-for-byte under
`data/publication-workspaces`.

## Updated Workflow

The new `RIS_Assisted_Positioning.m` and helper functions are separate from
the preserved scripts. The exhaustive simulator retains the supplied carrier
frequency, power, gains, bandwidth, noise figure, sampling, geometry, signal,
noise, and phase-noise equations. The hard-coded `10x10` random PN matrix now
follows `Mx` and `My`, which is required for the requested `8x8`, `12x12`, and
`20x20` cases.

The five sweeps are independent. This matches the paper figures and prevents
changes in one parameter from being incorrectly attributed to another.

## Numerical Validation

The regenerated curve coordinates have maximum numerical difference `0`
against the original MATLAB FIG data for:

- Beam-sweeping error ECDF.
- Azimuth and elevation error PDFs.
- RIS-size error ECDF, including `20x20`.
- BS down-tilt error ECDF.
- RIS PN error ECDF, including `PN=6` degrees.
- RIS ISD error ECDF.

The AOD boxplots copy the exact original MATLAB graphical objects. The EKF
trajectory and ECDF are newly computed and explicitly labeled as EKF; they are
not substituted for the paper's archived UKF result.

## Static Validation

MATLAB Code Analyzer completed on `La_V2.m` without syntax errors. Its reported
items are performance-oriented array-growth advisories and one unused input
argument advisory. The full stochastic beam-sweeping script was not executed
because it is computationally intensive and the preserved active case vector
does not match the later three-case post-processing loop.
