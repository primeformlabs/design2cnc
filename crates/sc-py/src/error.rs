//! Unified error type mapping standard Python built-in exception classes plus an
//! extensible `Custom` variant for caller-defined domain exception subclasses.

use std::borrow::Cow;
use thiserror::Error;

#[derive(Debug, Error, Clone, PartialEq)]
pub enum ScError {
    // --- Standard Python built-in exceptions ---
    #[error("ValueError: {0}")]
    ValueError(String),
    #[error("TypeError: {0}")]
    TypeError(String),
    #[error("KeyError: {0}")]
    KeyError(String),
    #[error("IndexError: {0}")]
    IndexError(String),
    #[error("AttributeError: {0}")]
    AttributeError(String),
    #[error("RuntimeError: {0}")]
    RuntimeError(String),
    #[error("OSError: {0}")]
    OsError(String),
    #[error("FileNotFoundError: {0}")]
    FileNotFoundError(String),
    #[error("PermissionError: {0}")]
    PermissionError(String),
    #[error("TimeoutError: {0}")]
    TimeoutError(String),
    #[error("OverflowError: {0}")]
    OverflowError(String),
    #[error("ZeroDivisionError: {0}")]
    ZeroDivisionError(String),
    #[error("ArithmeticError: {0}")]
    ArithmeticError(String),
    #[error("JSONDecodeError: {0}")]
    JsonDecodeError(String),
    #[error("ImportError: {0}")]
    ImportError(String),
    #[error("NotImplementedError: {0}")]
    NotImplementedError(String),
    #[error("EOFError: {0}")]
    EofError(String),
    #[error("AssertionError: {0}")]
    AssertionError(String),
    #[error("StopIteration: {0}")]
    StopIteration(String),
    #[error("SystemExit({code}): {message}")]
    SystemExit { code: i32, message: String },
    #[error("Exception: {0}")]
    Exception(String),

    /// Extensible variant for any caller-defined Python exception subclass.
    #[error("{kind}: {message}")]
    Custom {
        kind: Cow<'static, str>,
        message: String,
    },
}

pub type ScResult<T> = Result<T, ScError>;

impl ScError {
    pub fn value_error(msg: impl Into<String>) -> Self {
        Self::ValueError(msg.into())
    }

    pub fn type_error(msg: impl Into<String>) -> Self {
        Self::TypeError(msg.into())
    }

    pub fn key_error(msg: impl Into<String>) -> Self {
        Self::KeyError(msg.into())
    }

    pub fn index_error(msg: impl Into<String>) -> Self {
        Self::IndexError(msg.into())
    }

    pub fn runtime_error(msg: impl Into<String>) -> Self {
        Self::RuntimeError(msg.into())
    }

    pub fn os_error(msg: impl Into<String>) -> Self {
        Self::OsError(msg.into())
    }

    pub fn custom(kind: impl Into<Cow<'static, str>>, message: impl Into<String>) -> Self {
        Self::Custom {
            kind: kind.into(),
            message: message.into(),
        }
    }

    /// Python exception class name (e.g. `"ValueError"` or custom subclass name).
    pub fn py_type(&self) -> &str {
        match self {
            Self::ValueError(_) => "ValueError",
            Self::TypeError(_) => "TypeError",
            Self::KeyError(_) => "KeyError",
            Self::IndexError(_) => "IndexError",
            Self::AttributeError(_) => "AttributeError",
            Self::RuntimeError(_) => "RuntimeError",
            Self::OsError(_) => "OSError",
            Self::FileNotFoundError(_) => "FileNotFoundError",
            Self::PermissionError(_) => "PermissionError",
            Self::TimeoutError(_) => "TimeoutError",
            Self::OverflowError(_) => "OverflowError",
            Self::ZeroDivisionError(_) => "ZeroDivisionError",
            Self::ArithmeticError(_) => "ArithmeticError",
            Self::JsonDecodeError(_) => "JSONDecodeError",
            Self::ImportError(_) => "ImportError",
            Self::NotImplementedError(_) => "NotImplementedError",
            Self::EofError(_) => "EOFError",
            Self::AssertionError(_) => "AssertionError",
            Self::StopIteration(_) => "StopIteration",
            Self::SystemExit { .. } => "SystemExit",
            Self::Exception(_) => "Exception",
            Self::Custom { kind, .. } => kind.as_ref(),
        }
    }

    /// Alias for [`Self::py_type`].
    pub fn class_name(&self) -> &str {
        self.py_type()
    }

    /// True if this error is `ScError::Custom` with the given `kind`.
    pub fn is_custom(&self, expected: &str) -> bool {
        matches!(self, Self::Custom { kind, .. } if kind.as_ref() == expected)
    }

    /// Returns the message if this error is `ScError::Custom` with the given `kind`.
    pub fn as_custom(&self, expected: &str) -> Option<&str> {
        match self {
            Self::Custom { kind, message } if kind.as_ref() == expected => Some(message.as_str()),
            _ => None,
        }
    }

    /// Raw Python `str(exc)` message without class prefix.
    pub fn message(&self) -> &str {
        match self {
            Self::ValueError(m)
            | Self::TypeError(m)
            | Self::KeyError(m)
            | Self::IndexError(m)
            | Self::AttributeError(m)
            | Self::RuntimeError(m)
            | Self::OsError(m)
            | Self::FileNotFoundError(m)
            | Self::PermissionError(m)
            | Self::TimeoutError(m)
            | Self::OverflowError(m)
            | Self::ZeroDivisionError(m)
            | Self::ArithmeticError(m)
            | Self::JsonDecodeError(m)
            | Self::ImportError(m)
            | Self::NotImplementedError(m)
            | Self::EofError(m)
            | Self::AssertionError(m)
            | Self::StopIteration(m)
            | Self::Exception(m) => m.as_str(),
            Self::SystemExit { message, .. } | Self::Custom { message, .. } => message.as_str(),
        }
    }

    /// True if this error matches Python `except OSError:` (including subclasses).
    pub fn is_os_error(&self) -> bool {
        matches!(
            self,
            Self::OsError(_)
                | Self::FileNotFoundError(_)
                | Self::PermissionError(_)
                | Self::TimeoutError(_)
        )
    }

    /// True if this error matches Python `except ValueError:` (including `JSONDecodeError`).
    pub fn is_value_error(&self) -> bool {
        matches!(self, Self::ValueError(_) | Self::JsonDecodeError(_))
    }

    /// True if this error matches Python `except ArithmeticError:` (including `OverflowError`, `ZeroDivisionError`).
    pub fn is_arithmetic_error(&self) -> bool {
        matches!(
            self,
            Self::ArithmeticError(_) | Self::OverflowError(_) | Self::ZeroDivisionError(_)
        )
    }
}

impl From<std::io::Error> for ScError {
    fn from(err: std::io::Error) -> Self {
        match err.kind() {
            std::io::ErrorKind::NotFound => Self::FileNotFoundError(err.to_string()),
            std::io::ErrorKind::PermissionDenied => Self::PermissionError(err.to_string()),
            std::io::ErrorKind::TimedOut => Self::TimeoutError(err.to_string()),
            _ => Self::OsError(err.to_string()),
        }
    }
}

impl From<serde_json::Error> for ScError {
    fn from(err: serde_json::Error) -> Self {
        Self::JsonDecodeError(err.to_string())
    }
}
