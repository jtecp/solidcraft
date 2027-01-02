//! An Emboss or Deboss may save a round as its picked `face` with its sketch on the plane beside
//! that round, its profiles on both: they then follow the round. Older designs need no
//! transformation: their features keep the faces they saved. The last release opens such a design
//! with a warning about the newer format, and fails to rebuild the feature, since it follows a
//! round only from a sketch tangent to it between its ends.
