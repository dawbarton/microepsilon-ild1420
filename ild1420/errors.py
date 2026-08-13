"""Error and warning codes returned by the ILD1420 ASCII command interface.

Reference: optoNCDT 1420 manual, Appendix A 3.7 "Error Messages".
"""

from __future__ import annotations

ERROR_CODES: dict[str, str] = {
    "E100": "Internal error",
    "E104": "Timeout while mastering",
    "E200": "I/O operation failed: cannot write data to the output channel",
    "E202": "Access denied: login as expert (PROFESSIONAL) is necessary",
    "E204": "Received unsupported character",
    "E210": "Unknown command",
    "E214": "Entered command is too long to be processed (greater than 255 bytes)",
    "E220": "Timeout, command aborted",
    "E232": "Wrong parameter count",
    "E234": "Wrong or unknown parameter type",
    "E236": "Value is out of range or the format is invalid",
    "E262": "Active signal transmission, please stop the data transmission first",
    "E320": "Wrong info-data of the update (update only)",
    "E321": "Update file is too large (update only)",
    "E322": "Error during data transmission of the update (update only)",
    "E323": "Timeout during the update (update only)",
    "E331": "Validation of import file failed",
    "E332": "Error during import",
    "E333": "No overwrite during import allowed (FORCE required)",
    "E350": "The new passwords are not identical",
    "E360": "Name already exists or is not allowed",
    "E361": "Name begins or ends with spaces, or is empty",
    "E362": "Storage region is full",
    "E363": "Setting name not found",
    "E364": "Setting is invalid",
    "E600": "ROI begin is greater than ROI end",
    "E602": "Master value is out of range",
    "E616": "Software triggering is not active",
}

WARNING_CODES: dict[str, str] = {
    "W320": "The measuring output has been adapted automatically",
    "W570": "The input has been adapted automatically to a limited range",
}


class ILD1420Error(Exception):
    """Raised when the sensor replies with an ``Exxx`` error message."""

    def __init__(self, code: str, message: str | None = None, command: str | None = None):
        self.code = code
        self.message = message or ERROR_CODES.get(code, "Unknown error")
        self.command = command
        text = f"{code}: {self.message}"
        if command:
            text = f"{text} (command: {command!r})"
        super().__init__(text)


class ILD1420Warning(UserWarning):
    """Raised via warnings.warn() when the sensor replies with a ``Wxxx`` warning."""
