# Phase 1: Find the jams

Status: not started.

Scope (from the project spec):

- Pull Caltrans PeMS loop-detector data for northbound and southbound I-405 through the Sepulveda Pass over a few months. PeMS needs a free account.
- Build time-space speed plots.
- Detect stop-and-go waves: slowdowns that move backward (upstream) at roughly 15 to 20 km/h.
- Remove events tied to incidents or lane closures using PeMS incident records. What remains are candidate phantom jams.
- Train a simple model to spot a wave forming early, and validate the approach on I-24 MOTION trajectory data.
- Output: a map of where and when phantom jams form on the 405, and an early-warning detector.

No results yet. Raw data stays out of git (see `.gitignore`).
