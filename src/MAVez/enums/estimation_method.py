from enum import Enum

class EstimationMethod(str, Enum):
    """Enum for estimation methods."""
    MEASURED = "measured"
    PREDICTED = "predicted"
    INTERPOLATED = "interpolated"