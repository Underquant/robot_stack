"""SbRos2grinder backend entry point backed by the Common wheel/package."""

if __name__ == "__main__":
    from pathlib import Path
    import sys

    project_root = Path(__file__).resolve().parent
    common_python = project_root.parents[1] / "Common" / "python"
    if common_python.is_dir() and str(common_python) not in sys.path:
        sys.path.insert(0, str(common_python))

    from sbkit.common import set_project_root

    set_project_root(str(project_root))
    from app.config import SERVER_HOST, SERVER_PORT
    from app import app
    from app.routes import api  # noqa: F401
    import uvicorn

    uvicorn.run(
        app,
        host=SERVER_HOST,
        port=SERVER_PORT,
        access_log=False,
        log_level="warning",
    )
