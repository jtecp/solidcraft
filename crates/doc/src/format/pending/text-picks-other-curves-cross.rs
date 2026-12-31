//! A profile pick that takes the letters of whole sketch texts (`text_regions`) holds where other
//! curves of the sketch cross the letters: it takes all their pieces. Older designs need no
//! transformation, their picks are read as before. The last release opens a design with such a
//! crossing with a warning about the newer format, and fails to rebuild the feature, since it
//! refuses a letter that other curves cut.
