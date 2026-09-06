# Cinematic regression fixtures

These fixtures are deterministic synthetic Python routes. They contain no
uploaded GPX data, file IDs, filenames, or local filesystem dependencies.

- `severe_fold_tight_return` is a coincident out-and-back fold. It exercises
  camera/target convergence, near-180-degree view rotation, and route reversal.
- `severe_fold_offset_return` is an asymmetric fold with a two-metre lateral
  offset. It exercises the same detector conjunction without relying on a
  perfectly symmetric path.
- `ordinary_gentle_curve` contains sustained curvature and elevation change
  without a severe reversal.
- `ordinary_grid_turns` contains several substantial direction changes,
  demonstrating that ordinary turns alone do not trigger the fold profile.

Route construction uses an independent local metre-to-geographic conversion,
so changes to production camera geometry cannot silently rewrite the fixtures.
Golden detector positions and severity values are asserted with tolerances;
full floating-point frame snapshots are deliberately avoided.
