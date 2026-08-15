import json
import uuid
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, File, HTTPException, UploadFile
from fastapi.responses import FileResponse

from .database import Database
from .job_manager import JobManager
from .models import (
    CreateJobRequest,
    CreateJobResponse,
    JobResponse,
)


DATA_DIR = Path("/data")
UPLOADS_DIR = DATA_DIR / "uploads"
JOBS_DIR = DATA_DIR / "jobs"


database = Database(
    str(DATA_DIR / "worker.db")
)

job_manager = JobManager(database)


@asynccontextmanager
async def lifespan(app: FastAPI):

    UPLOADS_DIR.mkdir(
        parents=True,
        exist_ok=True,
    )

    JOBS_DIR.mkdir(
        parents=True,
        exist_ok=True,
    )

    await job_manager.start()

    yield

    await job_manager.stop()


app = FastAPI(
    title="Python Worker",
    version="1.0.0",
    lifespan=lifespan,
)


@app.get("/api/v1/health")
def health():

    return {
        "status": "ok",
        "service": "python-worker",
        "api_version": "v1",
    }


@app.get("/api/v1/projects")
def projects():

    projects = []

    scripts_dir = Path("/scripts")

    if not scripts_dir.exists():
        return projects

    for directory in sorted(scripts_dir.iterdir()):

        if not directory.is_dir():
            continue

        task_file = directory / "task.py"

        if not task_file.exists():
            continue

        description = "No description provided"

        try:

            module = JobManager._load_project(
                directory.name
            )

            description = getattr(
                module,
                "DESCRIPTION",
                description,
            )

        except Exception as exc:

            description = (
                f"Failed to load project: {exc}"
            )

        projects.append(
            {
                "name": directory.name,
                "description": description,
            }
        )

    return projects


@app.post("/api/v1/files")
async def upload_file(
    file: UploadFile = File(...)
):
    """
    Upload a file into the worker's generic upload area.

    The returned file_id can subsequently be referenced
    by a job.
    """

    file_id = str(uuid.uuid4())

    # Never trust a complete path supplied by the client.
    # Keep only the filename itself.
    original_name = Path(
        file.filename or "upload"
    ).name

    if not original_name:
        original_name = "upload"

    upload_directory = (
        UPLOADS_DIR / file_id
    )

    upload_directory.mkdir(
        parents=True,
        exist_ok=True,
    )

    destination = (
        upload_directory / original_name
    )

    with destination.open("wb") as output:

        while True:

            chunk = await file.read(
                1024 * 1024
            )

            if not chunk:
                break

            output.write(chunk)

    return {
        "file_id": file_id,
        "filename": original_name,
    }


@app.post(
    "/api/v1/jobs",
    response_model=CreateJobResponse,
)
async def create_job(
    request: CreateJobRequest,
):

    try:

        # Verify that the project exists.
        JobManager._load_project(
            request.project
        )

    except Exception as exc:

        raise HTTPException(
            status_code=400,
            detail=str(exc),
        )

    job_id = await job_manager.submit(
        project=request.project,
        input_data=request.input,
        options=request.options,
    )

    return {
        "job_id": job_id,
        "project": request.project,
        "status": "queued",
    }


@app.get(
    "/api/v1/jobs/{job_id}",
    response_model=JobResponse,
)
def get_job(job_id: str):

    job = database.get_job(job_id)

    if not job:

        raise HTTPException(
            status_code=404,
            detail="Job not found",
        )

    return {
        "job_id": job["id"],
        "project": job["project"],
        "status": job["status"],
        "progress": job["progress"],
        "result": (
            json.loads(job["result_json"])
            if job["result_json"]
            else None
        ),
        "error": (
            json.loads(job["error_json"])
            if job["error_json"]
            else None
        ),
        "created_at": job["created_at"],
        "started_at": job["started_at"],
        "completed_at": job["completed_at"],
    }


@app.get("/api/v1/jobs/{job_id}/result")
def get_result(job_id: str):

    job = database.get_job(job_id)

    if not job:

        raise HTTPException(
            status_code=404,
            detail="Job not found",
        )

    if job["status"] != "completed":

        raise HTTPException(
            status_code=409,
            detail=(
                f"Job is not completed. "
                f"Current status: {job['status']}"
            ),
        )

    result = json.loads(
        job["result_json"]
    )

    filename = result.get("filename")

    if not filename:

        raise HTTPException(
            status_code=500,
            detail="Job result has no filename",
        )

    file_path = (
        JOBS_DIR
        / job_id
        / "output"
        / filename
    )

    if not file_path.exists():

        raise HTTPException(
            status_code=404,
            detail="Result file not found",
        )

    return FileResponse(
        file_path,
        filename=filename,
        media_type="application/octet-stream",
    )
