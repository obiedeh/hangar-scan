"""Web front end: upload an object STL, run the full simulation in the background, download the PLY.

Background mode (per the brief): the judge uploads an STL, the run is queued and
executed by a worker thread, and the page shows progress and then the downloads
(stitched PLY, report, run log) and a link to the 3D playback of that run.

Run locally:  uvicorn web.app:app --host 0.0.0.0 --port 7860
"""

from __future__ import annotations

import json
import os
import queue
import statistics
import shutil
import threading
import time
import traceback
import uuid

from fastapi import FastAPI, File, HTTPException, UploadFile
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse
from fastapi.staticfiles import StaticFiles

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HANGAR = os.path.join(ROOT, "data", "Hangar_model.stl")
JOBS = os.environ.get("HANGARSCAN_JOBS", os.path.join(ROOT, "jobs"))
STATIC = os.path.join(ROOT, "web", "static")
#: The one configuration every upload runs with. A local ``run_sim.py`` run uses the same file.
SYSTEM = os.path.join(ROOT, "config", "system.yaml")
os.makedirs(JOBS, exist_ok=True)

app = FastAPI(title="Hangar Scan")
app.mount("/static", StaticFiles(directory=STATIC), name="static")
_q: "queue.Queue[str]" = queue.Queue()
_state: dict[str, dict] = {}
_lock = threading.Lock()


def _set(job: str, **kw):
    with _lock:
        _state.setdefault(job, {}).update(kw)
        with open(os.path.join(JOBS, job, "status.json"), "w") as f:
            json.dump(_state[job], f)


def _worker():
    try:
        from hangarscan.runner import run  # heavy imports stay in the worker
    except Exception:  # pragma: no cover
        # a broken install must not leave uploads queued forever: fail each job visibly
        err = traceback.format_exc()[-2000:]
        while True:
            job = _q.get()
            _set(job, status="failed", error="The simulator could not start on this server:\n" + err)
            _q.task_done()
    while True:
        job = _q.get()
        d = os.path.join(JOBS, job)
        log_lines: list[str] = []

        def log(msg: str):
            log_lines.append(f"{time.strftime('%H:%M:%S')}  {msg}")
            _set(job, log=log_lines[-40:])

        try:
            _set(job, status="running", started=time.time())
            report = run(HANGAR, os.path.join(d, "object.stl"), d, log=log, system_path=SYSTEM)
            _set(job, status="done", finished=time.time(), report=report)
        except Exception as e:  # pragma: no cover
            traceback.print_exc()  # the full trace stays in the server log
            _set(job, status="failed", error=f"The run stopped with an error: {e}")
        finally:
            _q.task_done()


def _recover():
    """After a restart, jobs left 'running' or 'queued' can never finish: mark them failed."""
    for j in os.listdir(JOBS):
        p = os.path.join(JOBS, j, "status.json")
        if os.path.exists(p):
            with open(p) as f:
                st = json.load(f)
            if st.get("status") in ("running", "queued"):
                st.update(status="failed", error="The server restarted during this run. Please upload the STL again.")
                with open(p, "w") as f:
                    json.dump(st, f)


_recover()
threading.Thread(target=_worker, daemon=True).start()


@app.get("/", response_class=HTMLResponse)
def index():
    with open(os.path.join(STATIC, "index.html")) as f:
        return f.read()


@app.get("/viewer", response_class=HTMLResponse)
def viewer():
    with open(os.path.join(STATIC, "viewer.html")) as f:
        return f.read()


def _mesh_problem(path: str) -> str | None:
    """Reason why an uploaded file cannot be simulated, or None. Runs before the job enters the queue."""
    import trimesh

    try:
        mesh = trimesh.load(path, file_type="stl", force="mesh")
        size = mesh.extents
    except Exception:
        return "This file could not be read as an STL mesh."
    if size is None or len(mesh.faces) == 0:
        return "This STL contains no triangles."
    return None


@app.post("/api/run")
def submit(file: UploadFile = File(...)):
    """Accept one object STL and queue a run. A plain function, so a large upload does not block other requests."""
    if not file.filename.lower().endswith(".stl"):
        raise HTTPException(400, "Please upload an .stl file")
    job = time.strftime("%Y%m%d-%H%M%S-") + uuid.uuid4().hex[:6]
    d = os.path.join(JOBS, job)
    os.makedirs(d)
    with open(os.path.join(d, "object.stl"), "wb") as f:
        shutil.copyfileobj(file.file, f)
    problem = _mesh_problem(os.path.join(d, "object.stl"))
    if problem:
        shutil.rmtree(d, ignore_errors=True)
        raise HTTPException(400, problem)
    _set(job, status="queued", queued=time.time(), name=file.filename)
    _q.put(job)
    return {"job": job}


def _typical_run_s() -> float:
    """Median wall time of the runs finished since the server started, or 20 min before the first one."""
    with _lock:
        t = [s["finished"] - s["started"] for s in _state.values() if s.get("status") == "done" and "started" in s]
    return statistics.median(t) if t else 1200.0


def _queue_info(job: str) -> dict:
    """Live queue position and an estimated finish time (epoch seconds) for a job that is not finished."""
    with _lock:
        waiting = sorted((s["queued"], j) for j, s in _state.items() if s.get("status") == "queued")
        running = [s for s in _state.values() if s.get("status") == "running"]
        mine = dict(_state.get(job, {}))
    typical, now = _typical_run_s(), time.time()
    if mine.get("status") == "running":
        return {"eta": max(now + 60, mine["started"] + typical)}
    order = [j for _, j in waiting]
    if job not in order:
        return {}
    ahead = order.index(job)
    left = max(60.0, running[0]["started"] + typical - now) if running else 0.0
    return {"position": ahead + 1, "eta": now + left + (ahead + 1) * typical}


@app.get("/api/jobs/{job}")
def status(job: str):
    """Status of one job, with its live queue position and estimated finish time."""
    p = os.path.join(JOBS, job, "status.json")
    if not os.path.exists(p):
        raise HTTPException(404, "unknown job")
    with open(p) as f:
        st = json.load(f)
    return JSONResponse({**st, **_queue_info(job)})


@app.get("/api/jobs")
def jobs():
    out = []
    for j in sorted(os.listdir(JOBS), reverse=True)[:50]:
        p = os.path.join(JOBS, j, "status.json")
        if os.path.exists(p):
            with open(p) as f:
                s = json.load(f)
            out.append({"job": j, "status": s.get("status"), "name": s.get("name")})
    return out


ALLOWED = {"scan.ply", "report.json", "run_log.json", "preview.bin", "object.stl"}


@app.get("/jobs/{job}/{name}")
def files(job: str, name: str):
    if name not in ALLOWED or "/" in job or ".." in job:
        raise HTTPException(404)
    p = os.path.join(JOBS, job, name)
    if not os.path.exists(p):
        raise HTTPException(404)
    return FileResponse(p, filename=f"{job}_{name}" if name == "scan.ply" else name)
