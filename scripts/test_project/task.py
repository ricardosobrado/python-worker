from pathlib import Path


DESCRIPTION = "Simple test project for the Python Worker"


def run(payload: dict) -> dict:

    input_data = payload["input"]

    file_path = input_data.get("path")

    if not file_path:
        return {
            "message": f"Hello, {input_data.get('name', 'World')}!",
            "project": "test_project",
            "file": None,
        }

    path = Path(file_path)

    if not path.exists():
        raise FileNotFoundError(
            f"Input file does not exist: {path}"
        )

    file_size = path.stat().st_size

    return {
        "message": f"Hello, {input_data.get('name', 'World')}!",
        "project": "test_project",
        "file": {
            "filename": path.name,
            "size_bytes": file_size,
        },
    }
