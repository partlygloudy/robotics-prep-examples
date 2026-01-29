"""UI and API endpoint definitions."""

# Python standard libraries
import sys
import os
import threading
import asyncio
import time
import json
from contextlib import asynccontextmanager

# FastAPI
import uvicorn
from fastapi import FastAPI, HTTPException, Depends, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from starlette.responses import Response as StarletteResponse
from pydantic import BaseModel

# Custom robtics libraries
from navigation_2d.simulation.simulation import SingleRobotSimulation
from navigation_2d.shared.types import Position2D


# Simulation instance and state
sim = None
sim_state = {}
sim_lock = threading.Lock()


# Dependency to check if simulation is initialized
def requires_simulation():
    if sim is None:
        raise HTTPException(status_code=503, detail="Simulation not initialized")
    return sim


@asynccontextmanager
async def lifespan(_):
    """
    Start the simulation state publisher
    """
    asyncio.create_task(publish_sim_state(hz=30))
    yield

# Create FastAPI app
app = FastAPI(lifespan=lifespan)

# WebSocket clients
ws_clients = set()


# ------------------------------ #
# ----- HTTP GET ENDPOINTS ----- #
# ------------------------------ #


@app.get('/api/robot/map')
async def get_map(sim = Depends(requires_simulation)):
    """
    Returns the robot's map as JSON, with the map layers 
    encoded in base64 strings.
    """

    # Lock simulation while accessing map data
    maps = None
    with sim_lock:
        maps = sim.robot.global_planner.get_state_dict().copy()

    # Send response
    return StarletteResponse(
        content=json.dumps(maps),
        media_type='application/json'
    )


@app.get('/api/robot/global-plan')
async def get_global_plan(sim = Depends(requires_simulation)):
    """
    Returns the robot's current global plan as JSON
    """

    # Lock simulation while accessing plan data
    plan = None
    with sim_lock:
        if sim.robot.global_plan is not None:
            plan = sim.robot.global_plan.to_dict()

    # Send response
    return StarletteResponse(
        content=json.dumps(plan),
        media_type='application/json'
    )


# ------------------------------- #
# ----- HTTP POST ENDPOINTS ----- #
# ------------------------------- #


# Pydantic model for goal request
class GoalRequest(BaseModel):
    x: float
    y: float


@app.post('/api/robot/goal')
async def set_robot_goal(goal: GoalRequest, sim = Depends(requires_simulation)):
    
    # Parse the new goal
    target = Position2D(x=goal.x, y=goal.y)

    # Lock simulation while updating goal
    with sim_lock:
        sim.robot.set_target(target)

    # Send response
    return {"status": "ok"}


# -------------------------------------- #
# ----- WEBSOCKETS STATE PUBLISHER ----- #
# -------------------------------------- #


@app.websocket('/ws/sim/state')
async def ws_sim_state(ws: WebSocket):
    """
    WebSocket endpoint that streams robot and simulation state
    at a fixed rate
    """
    # Wait for a new connection
    await ws.accept()

    # Register new client
    ws_clients.add(ws)

    # Updates are sent in a separate task, here we just 
    # just wait for disconnect
    try:
        while True:
            await asyncio.sleep(60)

    # Cleanup
    except WebSocketDisconnect:
        ws_clients.remove(ws)
    finally:
        ws_clients.remove(ws)


async def publish_sim_state(hz):
    """
    Pushes current simulation state to each connected 
    WebSocket client at the configured Hz
    """
    global sim_state

    loop_time = 1.0 / hz
    state_snapshot = None

    while True:

        # Store reference time
        t_start = time.perf_counter()

        # Copy the current simulation state
        with sim_lock:
            state_snapshot = sim_state.copy()

        # Broadcast state
        disconnected = []
        for c in ws_clients:
            try:
                await c.send_json(state_snapshot)
            except WebSocketDisconnect:
                disconnected.append(c)
        
        # Remove disconnected clients
        for c in disconnected:
            ws_clients.remove(c)

        # Sleep until next update
        t_elapsed = time.perf_counter() - t_start
        await asyncio.sleep(max(0.0, loop_time - t_elapsed))


# -------------------------------- #
# ----- UI SERVING ENDPOINTS ----- #
# -------------------------------- #


# Path to static files
static_dir = os.path.join(os.path.dirname(__file__), 'static')


@app.get('/')
async def serve_index():
    """
    Serves the main UI HTML file
    """
    return FileResponse(os.path.join(static_dir, 'index.html'))


# Mount static files
app.mount('/static', StaticFiles(directory=static_dir), name='static')


# -------------------------- #
# ----- RUN SIMULATION ----- #
# -------------------------- #


def run_sim(sim, speedup_factor=1.0):
    """
    Runs the simulation loop in a background thread
    """
    global sim_state

    loop_start = time.perf_counter()
    while True:

        # Make sure sim exists
        if sim is None:
            time.sleep(0.1)
            continue

        # Advance the sim by one timestep
        sim.advance_sim()

        # Update simulation state snapshot
        with sim_lock:
            sim_state = sim.get_state_dict()

        # Sleep to maintain real-time pacing
        elapsed = time.perf_counter() - loop_start
        target_time = sim.dt / speedup_factor
        time.sleep(max(0.0, target_time - elapsed))
        loop_start += target_time


if __name__ == "__main__":

    # Read simulation config from command line arguments
    if len(sys.argv) < 2:
        print("Usage: python sim_ui.py <config_path> [dt] [port]")
        print("  > config_path: Path to robot configuration JSON file")
        print("  > dt:          Simulation timestep in seconds (default: 0.05)")
        print("  > port:        Web server port (default: 5000)")
        sys.exit(1)

    config_path = sys.argv[1]
    dt = float(sys.argv[2]) if len(sys.argv) > 2 else 0.05
    port = int(sys.argv[3]) if len(sys.argv) > 3 else 5000

    # Create the simulation instance
    sim = SingleRobotSimulation(config_path, dt)

    # Create and start simulation thread
    sim_thread = threading.Thread(target=run_sim, args=(sim,), daemon=True)
    sim_thread.start()

    # Start the FastAPI web server
    print(f"Starting web server on http://localhost:{port}")
    uvicorn.run(app, host='0.0.0.0', port=port, log_level='info')
