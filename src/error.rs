use std::{fmt, io};

#[derive(Debug)]
pub enum Error {
    /// The bitstream ended in the middle of a syntax structure.
    Truncated,
    /// The bitstream violates the H.264 specification.
    Invalid(&'static str),
    /// Valid H.264 that this driver does not decode (yet).
    Unsupported(&'static str),
    Io(io::Error),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            Error::Truncated => write!(f, "truncated bitstream"),
            Error::Invalid(s) => write!(f, "invalid bitstream: {s}"),
            Error::Unsupported(s) => write!(f, "unsupported: {s}"),
            Error::Io(e) => write!(f, "i/o: {e}"),
        }
    }
}

impl std::error::Error for Error {}

impl From<io::Error> for Error {
    fn from(e: io::Error) -> Self {
        Error::Io(e)
    }
}

pub type Result<T> = std::result::Result<T, Error>;
