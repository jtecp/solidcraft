//! A text's words can fill a number up with zeros: `number(Version, 0, 3)` writes 5 as `005`. It
//! is saved only when used; an older design's texts read as before. The last release opens a
//! design that has one with a warning about the newer format and keeps the text's outlines as
//! saved.
