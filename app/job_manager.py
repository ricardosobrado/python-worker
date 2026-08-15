import asyncio
import importlib.util
import json
import shutil
import sys
import traceback
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from .database import Database


SCRIPTS_DIR = Path("/scripts")
DATA_DIR = Path("/data")


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


class JobManager:

    def __init__(
        self,
        database: Database,
        max_concurrent_jobs: int = 1,
    ):
        self.database = database

        self.max_concurrent_jobs = (
            max_concurrent_jobs
        )

        self.queue = asyncio.Queue()

        self.worker_tasks: list[
            asyncio.Task
        ] = []

        self.running = False

    # =====================================================
    # Startup / shutdown
    # =====================================================

    async def start(self):
        """
        Start the asynchronous job workers.

        Any jobs that were queued before a restart are
        reloaded from the database.
        """

        if self.running:
            return

        self.running = True

        # Jobs that were running when the container stopped
        # are returned to the queued state.
        self.database.reset_running_jobs()

        # Reload queued jobs from the database.
        queued_jobs = (
            self.database.get_queued_jobs()
        )

        for job in queued_jobs:
            await self.queue.put(
                job["id"]
            )

        # Start worker tasks.
        for worker_id in range(
            self.max_concurrent_jobs
        ):
            task = asyncio.create_task(
                self._worker_loop(worker_id)
            )

            self.worker_tasks.append(task)

    async def stop(self):
        """
        Stop all worker tasks.
        """

        if not self.running:
            return

        self.running = False

        for task in self.worker_tasks:
            task.cancel()

        if self.worker_tasks:
            await asyncio.gather(
                *self.worker_tasks,
                return_exceptions=True,
            )

        self.worker_tasks.clear()

    # =====================================================
    # Submit job
    # =====================================================

    async def submit(
        self,
        project: str,
        input_data: dict[str, Any],
        options: dict[str, Any],
    ) -> str:
        """
        Create a new queued job and add it to the
        asynchronous worker queue.
        """

        job_id = str(
            uuid.uuid4()
        )

        created_at = utc_now()

        # Database.create_job() already sets:
        #
        # status   = queued
        # progress = 0
        #
        # so we must not pass those values here.
        self.database.create_job(
            job_id=job_id,
            project=project,
            input_data=input_data,
            options=options,
            created_at=created_at,
        )

        await self.queue.put(
            job_id
        )

        return job_id

    # =====================================================
    # Worker loop
    # =====================================================

    async def _worker_loop(
        self,
        worker_id: int,
    ):
        """
        Continuously consume jobs from the queue.
        """

        while self.running:

            job_id = await self.queue.get()

            try:
                await self._execute_job(
                    job_id
                )

            except Exception:
                # _execute_job() normally handles its own
                # exceptions and marks the job as failed.
                #
                # This catches unexpected worker-level
                # exceptions so the worker itself doesn't die.
                traceback.print_exc()

            finally:
                self.queue.task_done()

    # =====================================================
    # Execute job
    # =====================================================

    async def _execute_job(
        self,
        job_id: str,
    ):
        """
        Execute one job.
        """

        job = self.database.get_job(
            job_id
        )

        if not job:
            return

        project = job["project"]

        # SQLite stores these as JSON strings.
        input_data = json.loads(
            job["input_json"]
        )

        options = json.loads(
            job["options_json"]
        )

        started_at = utc_now()

        self.database.mark_running(
            job_id,
            started_at,
        )

        try:

            # ---------------------------------------------
            # Load project
            # ---------------------------------------------

            project_module = (
                self._load_project(
                    project
                )
            )

            # ---------------------------------------------
            # Prepare input files
            # ---------------------------------------------

            prepared_input = (
                self._prepare_input_files(
                    job_id,
                    input_data,
                )
            )

            # ---------------------------------------------
            # Create output directory
            # ---------------------------------------------

            output_dir = (
                DATA_DIR
                / "jobs"
                / job_id
                / "output"
            )

            output_dir.mkdir(
                parents=True,
                exist_ok=True,
            )

            # ---------------------------------------------
            # Build project payload
            # ---------------------------------------------

            payload = {
                "job_id": job_id,

                "project": project,

                "input": prepared_input,

                "options": options,

                "output_dir": str(
                    output_dir
                ),
            }

            # ---------------------------------------------
            # Execute project
            #
            # The project must expose:
            #
            #     run(payload)
            #
            # Rendering is synchronous from the project's
            # perspective, so run it in a thread to avoid
            # blocking the asyncio worker loop.
            # ---------------------------------------------

            result = await asyncio.to_thread(
                project_module.run,
                payload,
            )

            # ---------------------------------------------
            # Mark completed
            # ---------------------------------------------

            completed_at = utc_now()

            self.database.mark_completed(
                job_id,
                result,
                completed_at,
            )

        except Exception as exc:

            # ---------------------------------------------
            # Mark failed
            # ---------------------------------------------

            completed_at = utc_now()

            error = {
                "type": type(exc).__name__,

                "message": str(exc),

                "traceback": (
                    traceback.format_exc()
                ),
            }

            self.database.mark_failed(
                job_id,
                error,
                completed_at,
            )

            # Print the traceback to the container logs
            # as well.
            traceback.print_exc()

    # =====================================================
    # Load project
    # =====================================================

    @staticmethod
    def _load_project(
        project: str,
    ):
        """
        Dynamically load a project from:

            /scripts/<project>/task.py

        Project-local Python modules are made available
        while task.py is imported.

        For example:

            /scripts/gpx_flyover/
                task.py
                cameras/
                    __init__.py
                    base.py
                    chase.py

        allows task.py to use:

            from cameras import create_camera
        """

        project_dir = (
            SCRIPTS_DIR
            / project
        )

        if not project_dir.exists():

            raise ValueError(
                f"Project not found: "
                f"{project}"
            )

        if not project_dir.is_dir():

            raise ValueError(
                f"Project path is not "
                f"a directory: {project}"
            )

        task_path = (
            project_dir
            / "task.py"
        )

        if not task_path.exists():

            raise ValueError(
                f"Project task.py not found: "
                f"{task_path}"
            )

        if not task_path.is_file():

            raise ValueError(
                f"Project task.py is not "
                f"a file: {task_path}"
            )

        # -------------------------------------------------
        # Give every dynamically loaded project a unique
        # module name.
        # -------------------------------------------------

        module_name = (
            "worker_project_"
            + project
            + "_"
            + uuid.uuid4().hex
        )

        # -------------------------------------------------
        # Create module specification.
        # -------------------------------------------------

        spec = (
            importlib.util
            .spec_from_file_location(
                module_name,
                task_path,
            )
        )

        if spec is None:

            raise ValueError(
                f"Unable to create module "
                f"specification for project: "
                f"{project}"
            )

        if spec.loader is None:

            raise ValueError(
                f"Unable to create module "
                f"loader for project: "
                f"{project}"
            )

        module = (
            importlib.util
            .module_from_spec(spec)
        )

        # -------------------------------------------------
        # IMPORTANT:
        #
        # task.py may import modules that live inside the
        # project directory.
        #
        # Example:
        #
        # from cameras import create_camera
        #
        # Therefore /scripts/<project> must be available
        # on Python's module search path while task.py is
        # being loaded.
        # -------------------------------------------------

        project_dir_string = str(
            task_path.parent
        )

        path_was_added = False

        if project_dir_string not in sys.path:

            sys.path.insert(
                0,
                project_dir_string,
            )

            path_was_added = True

        try:

            spec.loader.exec_module(
                module
            )

        finally:

            # Keep the global sys.path clean after loading.
            #
            # The imported project modules remain available
            # to the loaded task module.
            if path_was_added:

                try:
                    sys.path.remove(
                        project_dir_string
                    )
                except ValueError:
                    pass

        # -------------------------------------------------
        # Every project must expose run(payload).
        # -------------------------------------------------

        if not hasattr(
            module,
            "run",
        ):

            raise ValueError(
                f"Project '{project}' "
                f"does not define "
                f"run(payload)"
            )

        if not callable(
            module.run
        ):

            raise ValueError(
                f"Project '{project}' "
                f"has a non-callable "
                f"run attribute"
            )

        return module

    # =====================================================
    # Prepare input files
    # =====================================================

    def _prepare_input_files(
        self,
        job_id: str,
        input_data: dict[str, Any],
    ) -> dict[str, Any]:
        """
        Prepare uploaded files for the project.

        A file uploaded through /api/v1/files is stored at:

            /data/uploads/<file_id>/<filename>

        For a job, the file is copied to:

            /data/jobs/<job_id>/input/<filename>

        The project receives the resulting local path.
        """

        prepared = dict(
            input_data
        )

        # -------------------------------------------------
        # Single file
        # -------------------------------------------------

        if "file_id" in input_data:

            file_id = input_data[
                "file_id"
            ]

            self._validate_file_id(
                file_id
            )

            source_dir = (
                DATA_DIR
                / "uploads"
                / file_id
            )

            if not source_dir.exists():

                raise ValueError(
                    f"File not found: "
                    f"{file_id}"
                )

            if not source_dir.is_dir():

                raise ValueError(
                    f"File input path is "
                    f"not a directory: "
                    f"{source_dir}"
                )

            files = [
                path
                for path in source_dir.iterdir()
                if path.is_file()
            ]

            if not files:

                raise ValueError(
                    f"No uploaded file "
                    f"found for file_id: "
                    f"{file_id}"
                )

            if len(files) > 1:

                raise ValueError(
                    f"Multiple uploaded files "
                    f"found for file_id: "
                    f"{file_id}"
                )

            source_file = files[0]

            # ---------------------------------------------
            # Job input directory
            # ---------------------------------------------

            job_input_dir = (
                DATA_DIR
                / "jobs"
                / job_id
                / "input"
            )

            job_input_dir.mkdir(
                parents=True,
                exist_ok=True,
            )

            destination = (
                job_input_dir
                / source_file.name
            )

            # ---------------------------------------------
            # Copy file
            # ---------------------------------------------

            shutil.copy2(
                source_file,
                destination,
            )

            # ---------------------------------------------
            # Return prepared input
            # ---------------------------------------------

            prepared["path"] = str(
                destination
            )

            prepared["filename"] = (
                source_file.name
            )

        # -------------------------------------------------
        # Multiple files
        # -------------------------------------------------

        if "file_ids" in input_data:

            file_ids = input_data[
                "file_ids"
            ]

            if not isinstance(
                file_ids,
                list,
            ):

                raise ValueError(
                    "file_ids must be a list"
                )

            prepared_files = []

            job_input_dir = (
                DATA_DIR
                / "jobs"
                / job_id
                / "input"
            )

            job_input_dir.mkdir(
                parents=True,
                exist_ok=True,
            )

            for file_id in file_ids:

                self._validate_file_id(
                    file_id
                )

                source_dir = (
                    DATA_DIR
                    / "uploads"
                    / file_id
                )

                if not source_dir.exists():

                    raise ValueError(
                        f"File not found: "
                        f"{file_id}"
                    )

                if not source_dir.is_dir():

                    raise ValueError(
                        f"File input path is "
                        f"not a directory: "
                        f"{source_dir}"
                    )

                files = [
                    path
                    for path in source_dir.iterdir()
                    if path.is_file()
                ]

                if not files:

                    raise ValueError(
                        f"No uploaded file "
                        f"found for file_id: "
                        f"{file_id}"
                    )

                if len(files) > 1:

                    raise ValueError(
                        f"Multiple uploaded files "
                        f"found for file_id: "
                        f"{file_id}"
                    )

                source_file = files[0]

                destination = (
                    job_input_dir
                    / source_file.name
                )

                shutil.copy2(
                    source_file,
                    destination,
                )

                prepared_files.append(
                    {
                        "file_id": file_id,

                        "filename":
                            source_file.name,

                        "path":
                            str(destination),
                    }
                )

            prepared["files"] = (
                prepared_files
            )

        return prepared

    # =====================================================
    # File ID validation
    # =====================================================

    @staticmethod
    def _validate_file_id(
        file_id: str,
    ):
        """
        Validate that file_id is a UUID.
        """

        try:

            uuid.UUID(
                file_id
            )

        except (
            ValueError,
            AttributeError,
            TypeError,
        ):

            raise ValueError(
                f"Invalid file_id: "
                f"{file_id}"
            )
