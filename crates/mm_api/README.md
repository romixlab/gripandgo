# mm_api

The micromouse's wire_weaver API: the solver serves it, the simulator or the loop on a real robot calls it. `init` takes the run's setup, `step` takes one tick's sensor frame and returns the drive command, and `solver` exposes the solver's state to observe.

`no_std` by default (feature `std` for hosts). Every number is a `ww_si` fixed-point value with its unit in the type: lengths in µm, speeds in µm/s, angles in µrad.
