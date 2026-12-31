# Simulated battery accounting

The nominal capacity is expressed in battery seconds. Each physics step subtracts elapsed simulation seconds multiplied by the domain load factor. The exploratory factor includes motion, climb, acceleration, wind, payload and temperature. These factors are illustrative until calibrated against measurements. Consumption is capped at remaining energy and stops after landing.

Each drone exposes `battery_diagnostics()` with current true and estimated charge fractions, an illustrative uncertainty bound, the estimated lower bound, accumulated consumption, minimum true charge, maximum observed estimation error and minimum estimated lower bound. Reset clears the accumulated values. The uncertainty bound is four percentage points when battery perturbations are active and zero otherwise. The simulator increases the bound to cover the largest absolute bias in a supplied profile. This is an exploratory envelope.

Reserve decisions use the lower estimated charge bound. Recovery and abort outcomes should be recorded separately from coverage reaching 95%. Energy per verified voxel should use the increase in verified free voxels and summed vehicle consumption. A zero denominator has no defined energy efficiency.

The reserve threshold and contingency remain simulation settings. Real deployment requires measured usable energy, validated uncertainty and vehicle-specific recovery procedures.
