import { SVG_NS } from './constants.js';
import { Shapes, RoboticsElements } from './shapes.js';

/* --- CONSTANTS --- */

const robotParams = {
    robotRadius: 0.5,
    wheelbase: 0.5
}

const SIM_STEP_MS = 50;

/* --- STATE VARIABLES --- */

// Map state (resolution, origin, dimensions)
let mapState = null;

// SVG group to draw everything inside of
let world;

// Overlay elements
let overlayElements = {};

// Hash trackers (for detecting changes)
let globalPlanHash = null;
let fetchGlobalPlan = false;

// Queue of  poses for drawing snake trail
const poseHistoryDurationSec = 25.0;
const poseHistory = [];
const maxPoseHistoryLen = poseHistoryDurationSec * (1000 / SIM_STEP_MS);

// Buffered state for requestAnimationFrame rendering
let pendingState = null;
let rafId = null;

// Zoom/pan state
let zoomState = {
    scale: 1.0,         // Current zoom scale (1.0 = fit to view)
    centerX: 0,         // View center X in world coordinates
    centerY: 0,         // View center Y in world coordinates
    baseWidth: 0,       // World width at scale 1.0
    baseHeight: 0,      // World height at scale 1.0
};
const ZOOM_FACTOR = 1.02;  // Zoom multiplier per scroll step
const MIN_ZOOM = 1.0;      // Minimum zoom (map fills viewport)
const MAX_ZOOM = 10.0;     // Maximum zoom (zoomed in)

// Pan state for click-drag
let panState = {
    isPanning: false,
    didDrag: false,
    startX: 0,
    startY: 0,
    startCenterX: 0,
    startCenterY: 0,
};
const PAN_THRESHOLD = 5;   // Pixels moved before considered a drag


/* --- PAGE SETUP --- */

$(document).ready(async function() {

    // Store reference to world group
    world = $('#world-group')[0];

    // Load the current map and set up the overlay
    await refreshMap();

    // Connect to websocket for receiving state updates
    connectToStateWs();

    // Set up mouse handlers for panning and clicking
    const overlay = $('#map-overlay')[0];
    overlay.addEventListener('mousedown', handleMouseDown);
    overlay.addEventListener('mousemove', handleMouseMove);
    overlay.addEventListener('mouseup', handleMouseUp);
    overlay.addEventListener('mouseleave', handleMouseUp);

    // Set up wheel handler for zooming
    overlay.addEventListener('wheel', handleZoom, { passive: false });

    // Set up home button to reset zoom
    $('#zoom-home-btn').on('click', resetZoom);

});


/**
 * Function to connect to the simulation state websocket
 * and set up the event handler that updates the display
 * when new state messages are received.
 */
function connectToStateWs() {

    // Create WebSocket connection
    const ws = new WebSocket("ws://localhost:5000/ws/sim/state");

    // Configure event handlers
    ws.onmessage = bufferStateUpdate;
    ws.onopen = startRenderLoop;
    ws.onclose = stopRenderLoop;

}


/**
 * Stores only the latest robot state data received over
 * the WS connection - renderer pulls from this buffer
 * when it's time to update the display.
 */
function bufferStateUpdate(event) {
    pendingState = event.data;
}


/**
 * Start the render loop
 */
function startRenderLoop() {

    // If loop already running, do nothing
    if (rafId !== null) return;

    function renderFrame() {

        // If there's new state to render, render it
        if (pendingState !== null) {
            updateSimState(pendingState);
            pendingState = null;
        }

        // Request next frame
        rafId = requestAnimationFrame(renderFrame);
    }

    // Start the loop
    rafId = requestAnimationFrame(renderFrame);
}


/**
 * Stop the render loop
 */
function stopRenderLoop() {
    if (rafId !== null) {
        cancelAnimationFrame(rafId);
        rafId = null;
    }
}


/**
 * Refresh the map display. Fetch the current occupancy grid
 * image from the server and set up the SVG overlay for drawing
 * in world coordinates.
 */
async function refreshMap() {

    // Attempt the fetch the map
    const response = await fetch('/api/robot/map');
    if (!response.ok) {
        return
    }

    // Parse the response
    const data = await response.json();

    // Read the base map data
    const baseMap = data.base_map;
    mapState = {
        width: baseMap.width,
        height: baseMap.height,
        resolution: baseMap.resolution,
        originX: baseMap.origin_x,
        originY: baseMap.origin_y,
        worldWidth: baseMap.width * baseMap.resolution,
        worldHeight: baseMap.height * baseMap.resolution,
    };

    // Get base map image
    const baseMapImg = new Image();
    baseMapImg.src = baseMap.grid_image;

    // Get inflated map image
    const inflatedMap = data.inflated_map;
    const inflatedMapImg = new Image();
    inflatedMapImg.src = inflatedMap.grid_image;

    // When both images are loaded, merge and set as source
    baseMapImg.onload = function() {
        inflatedMapImg.onload = function() {
            const mergedImg = mergeMaps(baseMapImg, inflatedMapImg);
            $('#map-image')[0].src = mergedImg.src;
        }
    }

    // Wait for the image to load before configuring the overlay
    await new Promise((resolve, reject) => {
        $('#map-image')[0].onload = resolve;
        $('#map-image')[0].onerror = reject;
    });

    // Update the SVG overlay based on the new map state
    refreshSvgOverlay();

    // Refresh any fixed map overlays (axes, gridlines, etc.)
    refreshFixedOverlays();

}


/**
 * Updates the SVG overlay used to plot information on the map.
 * Configures the viewBox and creates a transform group so that
 * (x, y) in world coords maps to the correct position on the map image.
 */
function refreshSvgOverlay() {

    const { originX, originY, worldWidth, worldHeight } = mapState;

    // Initialize zoom state - center on map, scale to fit
    zoomState.centerX = originX + worldWidth / 2;
    zoomState.centerY = originY + worldHeight / 2;
    zoomState.baseWidth = worldWidth;
    zoomState.baseHeight = worldHeight;
    zoomState.scale = 1.0;

    // Calculate initial zoom to fit the map in the viewport
    const wrapper = $('#map-wrapper')[0];
    const wrapperAspect = wrapper.clientWidth / wrapper.clientHeight;
    const mapAspect = worldWidth / worldHeight;

    // If map is wider than viewport, fit to width; otherwise fit to height
    if (mapAspect > wrapperAspect) {
        // Map is wider - fit to width (base dimensions already work)
        zoomState.baseWidth = worldWidth;
        zoomState.baseHeight = worldWidth / wrapperAspect;
    } else {
        // Map is taller - fit to height
        zoomState.baseHeight = worldHeight;
        zoomState.baseWidth = worldHeight * wrapperAspect;
    }

    // Apply initial viewBox
    updateViewBox();

    // Create a group to contain everything, which inverts the y-axis
    // and translates based on the map origin
    world.setAttribute('transform', `translate(0, ${2 * originY + worldHeight}) scale(1, -1)`);

    // Add the map image as an SVG image element
    addMapImageToSvg();
}


/**
 * Updates the SVG viewBox based on current zoom state.
 */
function updateViewBox() {
    const overlay = $('#map-overlay')[0];

    // Calculate view dimensions based on zoom scale
    const viewWidth = zoomState.baseWidth / zoomState.scale;
    const viewHeight = zoomState.baseHeight / zoomState.scale;

    // Calculate viewBox origin (top-left corner)
    const viewX = zoomState.centerX - viewWidth / 2;
    const viewY = zoomState.centerY - viewHeight / 2;

    overlay.setAttribute('viewBox', `${viewX} ${viewY} ${viewWidth} ${viewHeight}`);
    overlay.setAttribute('preserveAspectRatio', 'xMidYMid meet');
}


/**
 * Adds the map image as an SVG image element so it zooms with the overlay.
 */
function addMapImageToSvg() {
    const { originX, originY, worldWidth, worldHeight } = mapState;

    // Remove existing map image element if present
    if (overlayElements.mapImage) {
        world.removeChild(overlayElements.mapImage);
        overlayElements.mapImage = null;
    }

    // Get the image source from the hidden HTML img element
    const imgSrc = $('#map-image')[0].src;
    if (!imgSrc) return;

    // Create SVG image element
    const svgImage = document.createElementNS(SVG_NS, 'image');
    svgImage.setAttribute('href', imgSrc);
    svgImage.setAttribute('x', originX);
    svgImage.setAttribute('y', originY);
    svgImage.setAttribute('width', worldWidth);
    svgImage.setAttribute('height', worldHeight);
    svgImage.setAttribute('preserveAspectRatio', 'none');

    // The image needs to be flipped since we apply scale(1, -1) to world group
    // Apply a local transform to flip it back
    svgImage.setAttribute('transform', `translate(0, ${2 * originY + worldHeight}) scale(1, -1)`);

    // Insert at beginning so it's behind other elements
    world.insertBefore(svgImage, world.firstChild);
    overlayElements.mapImage = svgImage;
}


/**
 * Handles mouse wheel events for zooming the map.
 */
function handleZoom(event) {
    event.preventDefault();

    if (!mapState) return;

    const overlay = $('#map-overlay')[0];

    // Get mouse position in SVG coordinates (before zoom)
    const pt = overlay.createSVGPoint();
    pt.x = event.clientX;
    pt.y = event.clientY;
    const svgP = pt.matrixTransform(overlay.getScreenCTM().inverse());

    // Determine zoom direction
    const zoomIn = event.deltaY < 0;
    const factor = zoomIn ? ZOOM_FACTOR : (1 / ZOOM_FACTOR);

    // Calculate new scale (clamped)
    const newScale = Math.max(MIN_ZOOM, Math.min(MAX_ZOOM, zoomState.scale * factor));

    // If scale didn't change, nothing to do
    if (newScale === zoomState.scale) return;

    // Zoom centered on mouse position:
    // After zoom, the point under the mouse should stay in the same screen position
    const scaleRatio = newScale / zoomState.scale;

    // Adjust center so the mouse point stays fixed
    zoomState.centerX = svgP.x + (zoomState.centerX - svgP.x) / scaleRatio;
    zoomState.centerY = svgP.y + (zoomState.centerY - svgP.y) / scaleRatio;
    zoomState.scale = newScale;

    updateViewBox();
}


/**
 * Handles mouse down for initiating pan.
 */
function handleMouseDown(event) {
    if (!mapState) return;

    panState.isPanning = true;
    panState.startX = event.clientX;
    panState.startY = event.clientY;
    panState.startCenterX = zoomState.centerX;
    panState.startCenterY = zoomState.centerY;
    panState.didDrag = false;

    // Change cursor to indicate panning
    event.target.style.cursor = 'grabbing';
}


/**
 * Handles mouse move for panning.
 */
function handleMouseMove(event) {
    if (!panState.isPanning || !mapState) return;

    // Calculate pixel distance moved
    const dx = event.clientX - panState.startX;
    const dy = event.clientY - panState.startY;

    // Check if we've moved enough to be considered a drag
    if (Math.abs(dx) > PAN_THRESHOLD || Math.abs(dy) > PAN_THRESHOLD) {
        panState.didDrag = true;
    }

    if (!panState.didDrag) return;

    // Convert pixel delta to world coordinate delta
    const overlay = $('#map-overlay')[0];
    const viewBox = overlay.viewBox.baseVal;
    const rect = overlay.getBoundingClientRect();

    // Scale factor: world units per pixel
    const scaleX = viewBox.width / rect.width;
    const scaleY = viewBox.height / rect.height;

    // Update center (note: moving mouse right should move view left, hence negative)
    zoomState.centerX = panState.startCenterX - dx * scaleX;
    zoomState.centerY = panState.startCenterY - dy * scaleY;

    updateViewBox();
}


/**
 * Handles mouse up - ends pan or triggers click.
 */
function handleMouseUp(event) {
    if (!panState.isPanning) return;

    const wasDragging = panState.didDrag;
    panState.isPanning = false;
    panState.didDrag = false;

    // Reset cursor
    event.target.style.cursor = '';

    // If we didn't drag, treat as a click to set target
    if (!wasDragging) {
        setNewTarget(event);
    }
}


/**
 * Resets zoom and pan to default (map fills viewport).
 */
function resetZoom() {
    if (!mapState) return;

    const { originX, originY, worldWidth, worldHeight } = mapState;

    // Reset to center of map
    zoomState.centerX = originX + worldWidth / 2;
    zoomState.centerY = originY + worldHeight / 2;
    zoomState.scale = 1.0;

    updateViewBox();
}


/**
 * Updates any fixed overlays on the map (axes, gridlines, etc.)
 */
function refreshFixedOverlays() {
    
    // --- Draw/redraw coordinate frame at origin ---

    if (overlayElements.origin) {
        world.removeChild(overlayElements.origin);
        overlayElements.origin = null;
    }

    const origin = RoboticsElements.coordinateFrame(0, 0, 2.0);
    world.appendChild(origin);
    overlayElements.origin = origin;

    // --- Draw/redraw gridlines ---

    if (overlayElements.gridlines) {
        world.removeChild(overlayElements.gridlines);
        overlayElements.gridlines = null;
    }

    const { originX, originY, worldWidth, worldHeight } = mapState;
    const xMin = originX;
    const xMax = originX + worldWidth;
    const yMin = originY;
    const yMax = originY + worldHeight;

    const gridlines = RoboticsElements.gridlines(xMin, xMax, yMin, yMax, 2.0);
    world.appendChild(gridlines);
    overlayElements.gridlines = gridlines;

}


/**
 * Fetches the latest robot and simulation state from the
 * server and updates the SVG overlay
 */
async function updateSimState(data) {

    // If the map isn't set up yet, skip
    if (!mapState || !world) return;

    // Parse incoming state message
    const state = JSON.parse(data);
    const simState = state.simulation;
    const robotState = state.robot;


    // Update simulation state table
    $('#sim-time').text(simState.simulation_time.toFixed(1) + ' s');

    // Update robot state
    updateRobotState(robotState);

    // If global plan has changed, fetch and update
    if (fetchGlobalPlan) {
        updateGlobalPlan();
        fetchGlobalPlan = false;
    }

}


/**
 * Updates robot state in the SVG overlay and status panel
 * based on the latest data from the server.
 */
let lastRobotPos = null;
async function updateRobotState(r) {


    // --- EXTRACT DATA --- //


    // Estimated pose
    const est_x = r.estimated_pose.x;
    const est_y = r.estimated_pose.y;
    const est_theta = r.estimated_pose.theta;

    // Target pose and status
    const target_x = r.target.x;
    const target_y = r.target.y;
    const at_goal = r.at_goal;

    // Latest driving command
    const cmd_vel = r.cmd_velocity;
    const cmd_steering = r.cmd_steering;

    // Driving controller status
    const lookahead_x = r.controller.lookahead_point.x;
    const lookahead_y = r.controller.lookahead_point.y;

    // Hash of current path
    const globalPlanHashNew = r.global_plan_hash;

    // Check if global plan has changed
    if (globalPlanHashNew !== globalPlanHash) {
        globalPlanHash = globalPlanHashNew;
        fetchGlobalPlan = true;
    }


    // --- UPDATE STATUS PANEL --- //


    // Update estimated pose display
    $('#est-pose-x').text(est_x.toFixed(1));
    $('#est-pose-y').text(est_y.toFixed(1));
    $('#est-pose-theta').text(est_theta.toFixed(2));

    // Update at-goal status
    $('#at-goal').text(at_goal ? 'Yes' : 'No');

    // Update target position display
    if (at_goal) {
        $('#target-pos-x').text('—');
        $('#target-pos-y').text('—');
    } else {
        $('#target-pos-x').text(target_x.toFixed(1));
        $('#target-pos-y').text(target_y.toFixed(1));
    }

    // Update command display
    $('#cmd-vel').text(cmd_vel.toFixed(1));
    $('#cmd-steering').text(cmd_steering.toFixed(2));


    // --- UPDATE SVG OVERLAYS --- //


    // Create robot overlay if it doesn't exist
    if (!overlayElements.robot) {
        const robotShape = RoboticsElements.createCarLikeRobot(1.0, 0.6, robotParams.wheelbase);
        world.appendChild(robotShape);
        overlayElements.robot = robotShape;
    }

    // Update robot position, heading, and steering
    RoboticsElements.updateCarLikeRobot(
        overlayElements.robot,
        est_x,
        est_y,
        est_theta,
        cmd_steering
    );

    // If at goal, remove lookahead point if it exists
    if (at_goal) {
        if (overlayElements.lookaheadPoint) {
            world.removeChild(overlayElements.lookaheadPoint);
            overlayElements.lookaheadPoint = null;
        }
    } else {
        
        // If lookahead point doesn't exist, create it
        if (!overlayElements.lookaheadPoint) {
            const lookaheadPoint = Shapes.circle(lookahead_x, lookahead_y, 0.075, {
                className: 'lookahead-point'
            });
            world.appendChild(lookaheadPoint);
            overlayElements.lookaheadPoint = lookaheadPoint;
        } else {
            // Update existing lookahead point position
            overlayElements.lookaheadPoint.setAttribute('cx', lookahead_x);
            overlayElements.lookaheadPoint.setAttribute('cy', lookahead_y);
        }

    }

    // Update lookahead arc from robot to lookahead point
    if (at_goal) {
        // Hide arc when at goal
        if (overlayElements.lookaheadArc) {
            overlayElements.lookaheadArc.setAttribute('d', '');
        }
    } else {
        // Create arc path element if it doesn't exist
        if (!overlayElements.lookaheadArc) {
            const arcPath = document.createElementNS(SVG_NS, 'path');
            arcPath.classList.add('path-lookahead');
            world.appendChild(arcPath);
            overlayElements.lookaheadArc = arcPath;
        }

        // Compute and update the arc path
        const pose = { x: est_x, y: est_y, theta: est_theta };
        const point = { x: lookahead_x, y: lookahead_y };
        const d = RoboticsElements.computeArcPath(pose, point);
        overlayElements.lookaheadArc.setAttribute('d', d || '');
    }

    // Update pose history for snake trail
    poseHistory.push({ x: est_x, y: est_y });
    if (poseHistory.length > maxPoseHistoryLen) {
        poseHistory.shift();
    }

    // Create snake trail polyline if it doesn't exist
    if (!overlayElements.poseHistory) {
        const trailPath = document.createElementNS(SVG_NS, 'polyline');
        trailPath.classList.add('path-history');
        world.appendChild(trailPath);
        overlayElements.poseHistory = trailPath;
    }

    // Update snake trail points attribute
    if (poseHistory.length >= 2) {
        const pointsStr = poseHistory.map(p => `${p.x},${p.y}`).join(' ');
        overlayElements.poseHistory.setAttribute('points', pointsStr);
    }

}


/**
 * Re-draws the global plan on the SVG overlay
 * based on the latest path data fetched from the robot
 */
async function updateGlobalPlan() {

    try {

        // Send request to robot api
        const response = await fetch('/api/robot/global-plan');
        if (!response.ok) return;

        // Parse response
        const data = await response.json();

        // Extract global plan points
        if (!data.waypoints) {
            return;
        }

        const waypoints = data.waypoints;

        // Remove existing global plan if it exists
        if (overlayElements.globalPlan) {
            world.removeChild(overlayElements.globalPlan);
            overlayElements.globalPlan = null;
        }

        // Draw new global plan
        const globalPlanPath = Shapes.polyline(waypoints, {
            className: 'path-global'
        });
        world.appendChild(globalPlanPath);
        overlayElements.globalPlan = globalPlanPath;

        // Draw dot at the goal point
        if (overlayElements.goalPoint) {
            world.removeChild(overlayElements.goalPoint);
            overlayElements.goalPoint = null;
        }
        const goalPointData = waypoints[waypoints.length - 1];
        const goalPoint = Shapes.circle(goalPointData.x, goalPointData.y, 0.1, {
            className: 'goal-point'
        });
        world.appendChild(goalPoint);
        overlayElements.goalPoint = goalPoint;

    } catch (error) {
        console.error('Error requesting global plan:', error);
    }

}


/**
 * Function to send a new target pose to the robot, called
 * when the user clicks somewhere on the map.
 */
function setNewTarget(event) {

    // Get mouse position in SVG coords
    const svg = $('#map-overlay')[0];
    const pt = svg.createSVGPoint();
    pt.x = event.clientX;
    pt.y = event.clientY;
    const svgP = pt.matrixTransform(svg.getScreenCTM().inverse());

    // Convert from SVG coords (y-down) to world coords (y-up)
    const worldX = svgP.x;
    const worldY = 2 * mapState.originY + mapState.worldHeight - svgP.y;

    // Send target to server
    fetch('/api/robot/goal', {
        method: 'POST',
        headers: {
            'Content-Type': 'application/json',
        },
        body: JSON.stringify({
            x: worldX,
            y: worldY,
        }),
        
    }).then(response => {
        if (!response.ok) {
            console.error('Failed to set new target:', response.status);
        }
    }).catch(error => {
        console.error('Error setting new target:', error);
    });

}


/**
 * Merges the base map and the inflated map into a single image
 * with the inflated areas shown in semi-transparent gray.
 */
function mergeMaps(baseMapImg, inflatedMapImg, invertColors = false) {

    // Create offscreen canvas
    const canvas = document.createElement('canvas');
    canvas.width = baseMapImg.width;
    canvas.height = baseMapImg.height;
    const ctx = canvas.getContext('2d');

    // Draw base map
    ctx.drawImage(baseMapImg, 0, 0);

    // Draw inflated map with transparency
    ctx.globalAlpha = 0.25;
    ctx.drawImage(inflatedMapImg, 0, 0);
    ctx.globalAlpha = 1.0;

    // Optional: invert colors
    // if (invertColors) {
    //     const imageData = ctx.getImageData(0, 0, canvas.width, canvas.height);
    //     const data = imageData.data;
    //     for (let i = 0; i < data.length; i += 4) {
    //         data[i] = 255 - data[i];     // Red
    //         data[i + 1] = 255 - data[i + 1]; // Green
    //         data[i + 2] = 255 - data[i + 2]; // Blue
    //         // Alpha channel (data[i + 3]) remains unchanged
    //     }
    //     ctx.putImageData(imageData, 0, 0);
    // }

    // Create new image from canvas
    const mergedImg = new Image();
    mergedImg.src = canvas.toDataURL();
    return mergedImg;

}