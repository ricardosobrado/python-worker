window.__physicalCameraLastCalculated = null;


function physicalCameraCoordinateArray(coordinate) {

    if (typeof coordinate.toArray === "function") {
        return coordinate.toArray();
    }

    return [coordinate.lng, coordinate.lat];

}


function assertPhysicalCameraFinite(value, label) {

    if (!Number.isFinite(value)) {
        throw new Error(`${label} must be finite`);
    }

}


function assertPhysicalCameraCoordinate(coordinate, label) {

    if (
        !Array.isArray(coordinate)
        || coordinate.length !== 2
    ) {
        throw new Error(`${label} must be a longitude/latitude pair`);
    }

    assertPhysicalCameraFinite(coordinate[0], `${label} longitude`);
    assertPhysicalCameraFinite(coordinate[1], `${label} latitude`);

    if (
        coordinate[0] < -180
        || coordinate[0] > 180
        || coordinate[1] < -90
        || coordinate[1] > 90
    ) {
        throw new Error(`${label} is outside geographic bounds`);
    }

}


function assertPhysicalCameraOptions(options) {

    const center = physicalCameraCoordinateArray(options.center);

    assertPhysicalCameraCoordinate(center, "Calculated center");
    assertPhysicalCameraFinite(options.zoom, "Calculated zoom");
    assertPhysicalCameraFinite(options.bearing, "Calculated bearing");
    assertPhysicalCameraFinite(options.pitch, "Calculated pitch");

    if (options.zoom < 0 || options.zoom > 22) {
        throw new Error(`Calculated zoom is outside 0..22: ${options.zoom}`);
    }

    if (options.pitch < 0 || options.pitch > 90) {
        throw new Error(`Calculated pitch is outside 0..90: ${options.pitch}`);
    }

    return center;

}


window.setPhysicalCameraFrame = function(frame) {

    if (typeof map.calculateCameraOptionsFromTo !== "function") {
        throw new Error(
            "MapLibre calculateCameraOptionsFromTo is unavailable"
        );
    }

    const cameraCoordinates = [
        frame.camera_lon,
        frame.camera_lat
    ];

    const targetCoordinates = [
        frame.target_lon,
        frame.target_lat
    ];

    assertPhysicalCameraCoordinate(
        cameraCoordinates,
        "Camera position"
    );

    assertPhysicalCameraCoordinate(
        targetCoordinates,
        "Target position"
    );

    assertPhysicalCameraFinite(
        frame.camera_altitude,
        "Camera altitude"
    );

    assertPhysicalCameraFinite(
        frame.target_altitude,
        "Target altitude"
    );

    const cameraOptions = map.calculateCameraOptionsFromTo(
        cameraCoordinates,
        frame.camera_altitude,
        targetCoordinates,
        frame.target_altitude
    );

    const calculatedCenter = assertPhysicalCameraOptions(cameraOptions);

    window.__physicalCameraLastCalculated = {
        center: calculatedCenter,
        zoom: cameraOptions.zoom,
        bearing: cameraOptions.bearing,
        pitch: cameraOptions.pitch
    };

    map.jumpTo(cameraOptions);

};


window.getPhysicalCameraDiagnostics = function() {

    if (!window.__physicalCameraLastCalculated) {
        throw new Error("No physical camera frame has been set");
    }

    const actual = {
        center: map.getCenter().toArray(),
        zoom: map.getZoom(),
        bearing: map.getBearing(),
        pitch: map.getPitch()
    };

    assertPhysicalCameraCoordinate(actual.center, "Actual center");
    assertPhysicalCameraFinite(actual.zoom, "Actual zoom");
    assertPhysicalCameraFinite(actual.bearing, "Actual bearing");
    assertPhysicalCameraFinite(actual.pitch, "Actual pitch");

    return {
        calculated: window.__physicalCameraLastCalculated,
        actual: actual,
        flags: {
            pitch_clamped:
                Math.abs(
                    actual.pitch
                    - window.__physicalCameraLastCalculated.pitch
                ) > 0.000001,
            invalid_or_non_finite_state: false
        }
    };

};
