"""Policy tensors only; map queries and navigation decisions belong to the Tool."""
import math
from typing import Annotated
from pydantic import BaseModel, ConfigDict, Field, field_validator

# Inputs become float32 tensors; finite Python floats may still overflow there.
FLOAT32_MAX = 3.4028234663852886e38
Finite = Annotated[float, Field(allow_inf_nan=False, ge=-FLOAT32_MAX, le=FLOAT32_MAX)]
Vec3 = Annotated[list[Finite], Field(min_length=3, max_length=3)]
State = Annotated[list[Finite], Field(min_length=8, max_length=8)]
Obstacle = Annotated[list[Finite], Field(min_length=10, max_length=10)]
Beam = Annotated[list[Finite], Field(min_length=4, max_length=4)]


class InferRequest(BaseModel):
    model_config = ConfigDict(extra='forbid', allow_inf_nan=False)
    request_id: str = Field(default='', max_length=128)
    state: State
    lidar: Annotated[list[Beam], Field(min_length=36, max_length=36)]
    dynamic_obstacle: Annotated[list[Obstacle], Field(min_length=5, max_length=5)]
    direction: Vec3

    @field_validator('lidar')
    @classmethod
    def check_lidar(cls, value):
        if any(v < 0 or v > 4 for row in value for v in row):
            raise ValueError('lidar must encode 4m minus clipped ray range, in [0,4]')
        return value

    @field_validator('direction')
    @classmethod
    def check_direction(cls, value):
        if value[2] != 0 or math.hypot(*value[:2]) < 1e-6:
            raise ValueError('direction must be a nonzero horizontal target reference axis')
        return value


class InferResponse(BaseModel):
    model_config = ConfigDict(allow_inf_nan=False)
    request_id: str
    model_version: str
    device: str
    normalized_action: Vec3
    velocity_world: Vec3
    timings_ms: dict[str, float]
