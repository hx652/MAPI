"""Domain-specific errors raised by MAPI's input layer."""


class MapiError(Exception):
    """Base class for recoverable MAPI errors."""


class ConfigurationError(MapiError):
    """Raised when run or dataset configuration is inconsistent."""


class DatasetError(MapiError):
    """Raised when a dataset cannot provide a requested problem."""


class ProblemValidationError(MapiError):
    """Raised when a task does not satisfy the canonical problem schema."""


class ExportError(MapiError):
    """Raised when a backend-specific problem cannot be exported."""
