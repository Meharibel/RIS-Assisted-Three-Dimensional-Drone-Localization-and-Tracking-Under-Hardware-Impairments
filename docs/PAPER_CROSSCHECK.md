# Paper Cross-Check

The code, saved workspaces, original MATLAB figures, and published PDF were
cross-checked without changing the research files.

## Parameters That Match

The paper and supplied archive agree on the principal simulation setup:

- SISO transmitter with one BS antenna.
- Carrier frequency of 3.5 GHz.
- Two RIS units at known locations.
- BS at `[50, 0, 3]` m.
- RIS units at `[20, 100, 3]` m and `[80, 100, 3]` m.
- Half-wavelength element spacing.
- 20 signal samples in the active script.
- Exhaustive azimuth/elevation beam sweeping.
- Ray intersection for 3D position estimation.
- UKF tracking based on estimated 3D positions.

## Figure Mapping

| Paper result | Original archive |
| --- | --- |
| Figure 8: AOD accuracy | `az_box.fig`, `el_box.fig` |
| Figure 9: simulation setup | `SimulationSetUP.fig` |
| Figure 10: sweep increment | `Sweeping.fig` |
| Figure 11(a): RIS elements | `NumberOfElements.fig` |
| Figure 11(b): BS tilt | `BeamTilts.fig` |
| Figure 12(a): RIS phase noise | `PN_RIS.fig` |
| Figure 12(b): RIS ISD | `ISD.fig` |
| Figure 13(a): 3D paths | `3D_UKF_2.fig` |
| Figure 13(b): error CDF | `CDF_pos_trac_PN.fig` |

## Preserved Snapshot Differences

The final paper and the supplied `La_V2.m` are not the same experiment
snapshot:

1. The paper evaluates RIS configurations including `8x8`, `10x10`, `12x12`,
   and `20x20`. The active script currently sets `el = [10 12]`.
2. The script's post-processing section loops over three cases even though the
   active `el` vector contains two entries. A clean run can therefore reach an
   index error at the third case.
3. The paper evaluates phase noise up to 6 degrees. In the supplied script,
   the phase-noise addition inside `computePhaseShiftMatrix` is commented out.
4. The original archived `NumberOfElements.fig` contains three element-count
   curves, and `PN_RIS.fig` contains three phase-noise curves. The final
   published composite figures include an additional `20x20` curve and an
   additional `PN=6` curve.
5. The script uses unseeded `randn` calls for signal and noise generation.
   Re-running it can produce different random realizations.

No attempt was made to repair these differences by changing values, adding a
random seed, enabling commented equations, or inventing missing result curves.
Exact published panels are retained separately in
`results/published-reference/`, and original MATLAB artifacts remain in
`results/source/`.
