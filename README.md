
# Monolith

How accurately can a ₹5,000 desktop gantry position itself, and how much
can calibration improve it?

This repo is a build in progress. Each folder is one module:

- p02-serial-protocol: binary packet protocol with corruption tests
- p04-dsp-filter: FIR/IIR/notch filters in C, tested on synthetic data
- p09-error-budget: error budget and coordinate-mapping derivation

Status: software modules are developed first on synthetic data (labeled as
such). Hardware measurements will be added as parts are built.

# monolith
Budget desktop gantry instrument with custom firmware, DSP, and an error-characterization study.
