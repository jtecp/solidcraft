//! A Chamfer can carry `run_on`: true where it runs on past the ends of its edges, out of the
//! wider part under the step an edge ends on. It is saved only when on; an older design's chamfers
//! have none and end there, as they were built. The last release opens a design that has one with
//! a warning about the newer format, keeps the key and ends the chamfer at the step.
