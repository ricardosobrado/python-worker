import json
import sqlite3
from pathlib import Path
from typing import Any


class Database:
    def __init__(self, path: str):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)

        self.connection = sqlite3.connect(
            self.path,
            check_same_thread=False,
        )

        self.connection.row_factory = sqlite3.Row

        self._create_tables()

    def _create_tables(self):
        self.connection.execute(
            """
            CREATE TABLE IF NOT EXISTS jobs (
                id TEXT PRIMARY KEY,
                project TEXT NOT NULL,
                status TEXT NOT NULL,
                progress INTEGER NOT NULL DEFAULT 0,

                input_json TEXT NOT NULL,
                options_json TEXT NOT NULL,

                result_json TEXT,
                error_json TEXT,

                created_at TEXT NOT NULL,
                started_at TEXT,
                completed_at TEXT
            )
            """
        )

        self.connection.commit()

    def create_job(
        self,
        job_id: str,
        project: str,
        input_data: dict[str, Any],
        options: dict[str, Any],
        created_at: str,
    ):
        self.connection.execute(
            """
            INSERT INTO jobs (
                id,
                project,
                status,
                progress,
                input_json,
                options_json,
                created_at
            )
            VALUES (?, ?, 'queued', 0, ?, ?, ?)
            """,
            (
                job_id,
                project,
                json.dumps(input_data),
                json.dumps(options),
                created_at,
            ),
        )

        self.connection.commit()

    def get_job(self, job_id: str):
        cursor = self.connection.execute(
            "SELECT * FROM jobs WHERE id = ?",
            (job_id,),
        )

        return cursor.fetchone()

    def get_queued_jobs(self):
        cursor = self.connection.execute(
            """
            SELECT *
            FROM jobs
            WHERE status = 'queued'
            ORDER BY created_at ASC
            """
        )

        return cursor.fetchall()

    def reset_running_jobs(self):
        self.connection.execute(
            """
            UPDATE jobs
            SET status = 'queued',
                progress = 0,
                started_at = NULL
            WHERE status = 'running'
            """
        )

        self.connection.commit()

    def mark_running(self, job_id: str, started_at: str):
        self.connection.execute(
            """
            UPDATE jobs
            SET status = 'running',
                progress = 0,
                started_at = ?
            WHERE id = ?
            """,
            (started_at, job_id),
        )

        self.connection.commit()

    def update_progress(self, job_id: str, progress: int):
        self.connection.execute(
            """
            UPDATE jobs
            SET progress = ?
            WHERE id = ?
            """,
            (progress, job_id),
        )

        self.connection.commit()

    def mark_completed(
        self,
        job_id: str,
        result: dict[str, Any],
        completed_at: str,
    ):
        self.connection.execute(
            """
            UPDATE jobs
            SET status = 'completed',
                progress = 100,
                result_json = ?,
                completed_at = ?
            WHERE id = ?
            """,
            (
                json.dumps(result),
                completed_at,
                job_id,
            ),
        )

        self.connection.commit()

    def mark_failed(
        self,
        job_id: str,
        error: dict[str, Any],
        completed_at: str,
    ):
        self.connection.execute(
            """
            UPDATE jobs
            SET status = 'failed',
                error_json = ?,
                completed_at = ?
            WHERE id = ?
            """,
            (
                json.dumps(error),
                completed_at,
                job_id,
            ),
        )

        self.connection.commit()
