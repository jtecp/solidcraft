//! A design's properties can carry `save_counter`: the name of the user parameter the window's
//! Save raises by one before it writes a changed design. It is saved only when set; an older
//! design has none, and its saves count nothing. The last release opens a design that has one
//! with a warning about the newer format and keeps the key without counting.
