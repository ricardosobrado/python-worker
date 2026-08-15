from typing import Any, Literal

from pydantic import BaseModel, Field


JobStatus = Literal[
    "queued",
    "running",
    "completed",
    "failed",
]


class CreateJobRequest(BaseModel):
    project: str = Field(min_length=1, max_length=100)

    input: dict[str, Any] = Field(default_factory=dict)

    options: dict[str, Any] = Field(default_factory=dict)


class CreateJobResponse(BaseModel):
    job_id: str
    project: str
    status: JobStatus


class JobResponse(BaseModel):
    job_id: str
    project: str
    status: JobStatus
    progress: int

    result: dict[str, Any] | None = None
    error: dict[str, Any] | None = None

    created_at: str
    started_at: str | None = None
    completed_at: str | None = None
