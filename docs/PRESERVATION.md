# Preservation Record

## Unchanged Research Files

The following supplied files were copied byte-for-byte:

- `La_V2.m`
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

## Static Validation

MATLAB Code Analyzer completed on `La_V2.m` without syntax errors. Its reported
items are performance-oriented array-growth advisories and one unused input
argument advisory. The full stochastic beam-sweeping script was not executed
because it is computationally intensive and the preserved active case vector
does not match the later three-case post-processing loop.
