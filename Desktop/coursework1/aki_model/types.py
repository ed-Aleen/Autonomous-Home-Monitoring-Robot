from dataclasses import dataclass
from datetime import datetime
from typing import List, Optional



@dataclass(frozen=True)

class Measurements:
    """
    Parsed creatinine time series for one patient. times and values are aligned and sorted by time ascending.
    """
    times: List[datetime]
    values: List[float]
    @property
    def n(self) -> int:
        return len(self.values)
    @property
    def last_time(self) -> Optional[datetime]:
        return self.times[-1] if self.times else None
    
    @property
    def last_value(self) -> Optional[float]:
        return self.values[-1] if self.values else None
