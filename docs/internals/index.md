# Internals

These pages describe how rcllf is built, for people who change its code. The published
site leaves them out. The user documentation starts at
[How rcllf works](../start/how-it-works.md).

- [Architecture](architecture.md): the build steps, the generated packages and the
  reaction tables in contributor detail.
- [Code structure](code-structure.md): where the runtime packages, the Python tools,
  the LF runtime and the build files live.
- [Binding](binding.md): the C API of `ros2_lf_binding`, its startup sequence, its data
  structures and its tests.
- [system.json](system-json.md): every object and field of the file that
  `colcon lf-analyze` writes.
- [Resolved configuration model](resolved-model.md): the records of
  `resolved_model.json`, their provenance and the checks that stop generation.
- [ADR 0001: LF owns time](adr/0001-lf-owns-time.md): why every node clock follows LF
  logical time, with the rejected alternative.
- [ADR 0002: reaction IDs](adr/0002-rid-assignment.md): how each callback gets the
  number that its reaction calls it by.
