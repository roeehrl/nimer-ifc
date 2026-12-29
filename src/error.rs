use std::fmt;

/// Errors returned by `nimer-ifc` operations.
#[derive(Debug, Clone, PartialEq)]
pub enum IfcError {
    /// Malformed ISO-10303-21 STEP input at a byte/line position.
    StepSyntax {
        line: usize,
        column: usize,
        message: String,
    },
    /// Invalid 22-character `IfcGloballyUniqueId` or UUID string.
    InvalidGuid(String),
    /// Generated or input IFC failed structural/architectural validation.
    ValidationFailed(String),
    /// JSON serialization or deserialization error.
    Json(String),
    /// File I/O error.
    Io(String),
}

impl fmt::Display for IfcError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            IfcError::StepSyntax {
                line,
                column,
                message,
            } => write!(f, "STEP syntax error at {line}:{column}: {message}"),
            IfcError::InvalidGuid(msg) => write!(f, "Invalid IFC GlobalId: {msg}"),
            IfcError::ValidationFailed(msg) => write!(f, "IFC validation failed: {msg}"),
            IfcError::Json(msg) => write!(f, "JSON error: {msg}"),
            IfcError::Io(msg) => write!(f, "I/O error: {msg}"),
        }
    }
}

impl std::error::Error for IfcError {}

impl From<serde_json::Error> for IfcError {
    fn from(err: serde_json::Error) -> Self {
        IfcError::Json(err.to_string())
    }
}

impl From<std::io::Error> for IfcError {
    fn from(err: std::io::Error) -> Self {
        IfcError::Io(err.to_string())
    }
}
