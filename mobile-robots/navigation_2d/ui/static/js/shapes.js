import { SVG_NS } from './constants.js';

/**
 * Applies attributes to an SVG element.
 * Handles 'className' specially by adding to classList.
 */
function applyAttrs(el, attrs) {
    for (const [key, value] of Object.entries(attrs)) {
        if (key === 'className') {
            el.classList.add(...value.split(' '));
        } else {
            el.setAttribute(key, value);
        }
    }
}


/**
 * Methods to simplify drawing basic SVG shapes
 */
const Shapes = {

    /**
     * Creates a circle at world coordinates (x, y) with radius r
     */
    circle(x, y, radius, attrs = {}) {
        const circle = document.createElementNS(SVG_NS, 'circle');
        circle.setAttribute('cx', x);
        circle.setAttribute('cy', y);
        circle.setAttribute('r', radius);
        applyAttrs(circle, attrs);
        return circle;
    },

    /**
     * Creates a line from (x1, y1) to (x2, y2)
     */
    line(x1, y1, x2, y2, attrs = {}) {
        const line = document.createElementNS(SVG_NS, 'line');
        line.setAttribute('x1', x1);
        line.setAttribute('y1', y1);
        line.setAttribute('x2', x2);
        line.setAttribute('y2', y2);
        applyAttrs(line, attrs);
        return line;
    },

    /**
     * Creates a rectangle with bottom left corner at (x, y)
     * and a specified width, and height
     */
    rect(x, y, width, height, attrs = {}) {
        const rect = document.createElementNS(SVG_NS, 'rect');
        rect.setAttribute('x', x);
        rect.setAttribute('y', y);
        rect.setAttribute('width', width);
        rect.setAttribute('height', height);
        applyAttrs(rect, attrs);
        return rect;
    },

    /**
     * Creates a polyline through the given points.
     */
    polyline(points, attrs = {}) {
        const polyline = document.createElementNS(SVG_NS, 'polyline');
        const pointsStr = points.map(p => `${p.x},${p.y}`).join(' ');
        polyline.setAttribute('points', pointsStr);
        applyAttrs(polyline, attrs);
        return polyline;
    },

    /**
     * Creates a path using an SVG path string
     */
    path(d, attrs = {}) {
        const path = document.createElementNS(SVG_NS, 'path');
        path.setAttribute('d', d);
        applyAttrs(path, attrs);
        return path;
    },

    /**
     * Creates an arrow from (x1, y1) to (x2, y2) with a given head size.
     * Styled via CSS class 'arrow' (or custom className in attrs).
     */
    arrow(x1, y1, x2, y2, headSize = 0.2, attrs = {}) {

        const group = document.createElementNS(SVG_NS, 'g');

        // Apply className to group if provided, otherwise default to 'arrow'
        if (attrs.className) {
            group.classList.add(...attrs.className.split(' '));
        } else {
            group.classList.add('arrow');
        }

        // Line part (no inline styles - CSS handles it)
        const line = Shapes.line(x1, y1, x2, y2);
        group.appendChild(line);

        // Calculate direction
        const angle = Math.atan2(y2 - y1, x2 - x1);

        // Arrowhead points
        const arrowPoint1 = {
            x: x2 - headSize * Math.cos(angle - Math.PI / 6),
            y: y2 - headSize * Math.sin(angle - Math.PI / 6),
        };
        const arrowPoint2 = {
            x: x2 - headSize * Math.cos(angle + Math.PI / 6),
            y: y2 - headSize * Math.sin(angle + Math.PI / 6),
        };

        // Arrowhead part (no inline styles - CSS handles it)
        const arrowhead = Shapes.polyline(
            [arrowPoint1, { x: x2, y: y2 }, arrowPoint2]
        );
        group.appendChild(arrowhead);

        return group;
    }

};



/**
 * Methods to simplify drawing robotics related SVG elements
 */
const RoboticsElements = {

    /**
     * creates a pair of axis arrows representing a coordinate frame
     * origin at (x, y) with the given axis line lengths.
     * Styled via CSS classes: axis-x, axis-y, axis-origin
     */
    coordinateFrame(x, y, axisLength = 0.5, attrs = {}) {
        const group = document.createElementNS(SVG_NS, 'g');

        // X axis - styled via CSS class 'axis-x'
        const xAxis = Shapes.arrow(x, y, x + axisLength, y, axisLength / 4, {
            className: 'axis-x'
        });
        group.appendChild(xAxis);

        // Y axis - styled via CSS class 'axis-y'
        const yAxis = Shapes.arrow(x, y, x, y + axisLength, axisLength / 4, {
            className: 'axis-y'
        });
        group.appendChild(yAxis);

        // Circle at origin - styled via CSS class 'axis-origin'
        const originCircle = Shapes.circle(x, y, axisLength * 0.075, {
            className: 'axis-origin'
        });
        group.appendChild(originCircle);

        return group;

    },

    /**
     * creates a set of vertical and horizontal gridlines spaced at
     * the given interval, stretching from (xMin, yMin) to (xMax, yMax),
     * with aligned so that lines pass through the origin (0, 0).
     * Styled via CSS class 'gridline'.
     */
    gridlines(xMin, xMax, yMin, yMax, interval = 1.0, attrs = {}) {
        const group = document.createElementNS(SVG_NS, 'g');

        // Vertical lines
        let xStart = Math.ceil(xMin / interval) * interval;
        for (let x = xStart; x <= xMax; x += interval) {
            const line = Shapes.line(x, yMin, x, yMax, {
                className: 'gridline'
            });
            group.appendChild(line);
        }

        // Horizontal lines
        let yStart = Math.ceil(yMin / interval) * interval;
        for (let y = yStart; y <= yMax; y += interval) {
            const line = Shapes.line(xMin, y, xMax, y, {
                className: 'gridline'
            });
            group.appendChild(line);
        }

        return group;
    },

    /**
     * Creates a car-like robot SVG group with elements in local coordinates.
     * The origin is at the center of the rear axle.
     * Styled via CSS classes: robot-body, robot-wheel, robot-origin-arrow
     *
     * @param {number} bodyLength - Length of the robot body
     * @param {number} bodyWidth - Width of the robot body
     * @param {number} wheelbase - Distance between front and rear axles
     * @param {object} attrs - Additional SVG attributes
     * @returns {SVGGElement} SVG group containing the robot
     */
    createCarLikeRobot(bodyLength, bodyWidth, wheelbase, attrs = {}) {

        // Wheel dimensions as fractions of body dimensions
        const wheelLength = bodyLength * 0.35;
        const wheelWidth = bodyWidth * 0.25;

        // Track width (center-to-center distance between left and right wheels)
        const trackWidth = bodyWidth;

        // Body overhang beyond the axles (equal front and back, wheelbase centered)
        const bodyOverhang = (bodyLength - wheelbase) / 2;

        // Group to wrap all elements (will be transformed for position/heading)
        const group = document.createElementNS(SVG_NS, 'g');

        // Body rectangle - styled via CSS class 'robot-body'
        // Centered so rear axle is at x=0, front axle at x=wheelbase
        // Body extends from -bodyOverhang to wheelbase+bodyOverhang
        const body = Shapes.rect(
            -bodyOverhang,
            -bodyWidth / 2,
            bodyLength,
            bodyWidth,
            { className: 'robot-body' }
        );

        // Origin marker (arrow at center of rear axle, pointing forward)
        // Styled via CSS class 'robot-origin-arrow'
        const arrowLength = bodyLength / 2;
        const originMarker = Shapes.arrow(
            0, 0,
            arrowLength, 0,
            arrowLength * 0.3,
            { className: 'robot-origin-arrow' }
        );

        // Axle center positions (wheelbase = center-to-center distance between axles)
        // Robot origin (0,0) is at the center of the rear axle
        const rearAxleCenterX = 0;
        const frontAxleCenterX = wheelbase;

        // Helper to create a wheel rect centered at (cx, cy)
        // Shapes.rect takes (left_edge_x, bottom_edge_y, width, height)
        const createWheel = (cx, cy) => Shapes.rect(
            cx - wheelLength / 2,  // left edge
            cy - wheelWidth / 2,   // bottom edge
            wheelLength,
            wheelWidth,
            { className: 'robot-wheel' }
        );

        // Rear wheels - fixed, centered on rear axle (x = 0)
        const rearLeftWheel = createWheel(rearAxleCenterX, trackWidth / 2);
        const rearRightWheel = createWheel(rearAxleCenterX, -trackWidth / 2);

        // Front wheels - wrapped in groups for steering rotation
        // Each group's origin is at the wheel center so rotation works correctly
        const frontLeftGroup = document.createElementNS(SVG_NS, 'g');
        const frontLeftWheel = createWheel(0, 0);  // centered at group origin
        frontLeftGroup.appendChild(frontLeftWheel);
        frontLeftGroup.setAttribute('transform', `translate(${frontAxleCenterX}, ${trackWidth / 2})`);

        const frontRightGroup = document.createElementNS(SVG_NS, 'g');
        const frontRightWheel = createWheel(0, 0);  // centered at group origin
        frontRightGroup.appendChild(frontRightWheel);
        frontRightGroup.setAttribute('transform', `translate(${frontAxleCenterX}, ${-trackWidth / 2})`);

        // Store parameters for update function
        group.dataset.wheelbase = wheelbase;
        group.dataset.trackWidth = trackWidth;

        // Append in order: body, wheels, origin marker (origin on top)
        group.appendChild(body);
        group.appendChild(rearLeftWheel);
        group.appendChild(rearRightWheel);
        group.appendChild(frontLeftGroup);
        group.appendChild(frontRightGroup);
        group.appendChild(originMarker);

        return group;
    },

    /**
     * Updates a car-like robot group's position, heading,
     * and steering angle.
     *
     * @param {SVGGElement} group - The robot SVG group from createCarLikeRobot
     * @param {number} x - X position of rear axle center
     * @param {number} y - Y position of rear axle center
     * @param {number} heading - Heading angle in radians
     * @param {number} steeringAngle - Steering angle in radians
     */
    updateCarLikeRobot(group, x, y, heading, steeringAngle) {

        // Convert heading to degrees for SVG transform
        const headingDeg = heading * (180 / Math.PI);

        // Update group transform for position and heading
        group.setAttribute('transform', `translate(${x}, ${y}) rotate(${headingDeg})`);

        // Convert steering angle to degrees
        const steeringDeg = steeringAngle * (180 / Math.PI);

        // Retrieve stored parameters
        const wheelbase = parseFloat(group.dataset.wheelbase);
        const trackWidth = parseFloat(group.dataset.trackWidth);

        // Update front wheel rotations (children 3 and 4 are front wheel groups)
        const frontLeftGroup = group.children[3];
        const frontRightGroup = group.children[4];

        // Apply steering rotation to front wheels
        frontLeftGroup.setAttribute('transform', `translate(${wheelbase}, ${trackWidth / 2}) rotate(${steeringDeg})`);
        frontRightGroup.setAttribute('transform', `translate(${wheelbase}, ${-trackWidth / 2}) rotate(${steeringDeg})`);
    },

    /**
     * Computes the SVG path `d` string for a circular arc from a pose to a point.
     * Returns null if the arc shouldn't be drawn (e.g., large arc case).
     */
    computeArcPath(pose, point) {

        // Vector from pose to point
        const dx = point.x - pose.x;
        const dy = point.y - pose.y;

        // Angle from pose to point
        const angleToPoint = Math.atan2(dy, dx);

        // Heading difference
        let dTheta = angleToPoint - pose.theta;
        dTheta = ((dTheta + Math.PI) % (2 * Math.PI)) - Math.PI; // Wrap to [-pi, pi]

        // If heading difference is near zero, return a straight line path
        if (Math.abs(dTheta) < 1e-3) {
            return `M ${pose.x} ${pose.y} L ${point.x} ${point.y}`;
        }

        // Compute radius of the arc
        const distance = Math.sqrt(dx * dx + dy * dy);
        const radius = distance / (2 * Math.sin(dTheta / 2));

        // Determine if the arc is large-arc or not
        const largeArcFlag = (Math.abs(dTheta) > Math.PI) ? 1 : 0;

        // If large arc, don't draw
        if (largeArcFlag === 1) {
            return null;
        }

        // Sweep flag (1 for CCW, 0 for CW)
        const sweepFlag = (dTheta > 0) ? 1 : 0;

        return `M ${pose.x} ${pose.y} A ${Math.abs(radius)} ${Math.abs(radius)} 0 ${largeArcFlag} ${sweepFlag} ${point.x} ${point.y}`;
    },

    /**
     * Given a pose (point and heading) and a second point, draws a circular
     * arc from the pose to the point.
     * Styled via CSS class 'path-lookahead'.
     */
    circularArc(pose, point, attrs = {}) {

        const group = document.createElementNS(SVG_NS, 'g');
        const d = this.computeArcPath(pose, point);

        if (d === null) {
            return group;
        }

        const arcPath = Shapes.path(d, {
            className: 'path-lookahead'
        });

        group.appendChild(arcPath);
        return group;

    }

};

export { Shapes, RoboticsElements };
