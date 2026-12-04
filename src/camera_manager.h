#pragma once
#include <raylib.h>

/**
 * \class CameraManager
 * \brief Manages a 3D camera that follows the drone from a set offset.
 *
 * Stores a Raylib Camera3D along with its local position, look target, and up direction
 * relative to the drone. Updating the manager rotates those offsets to match the drone's
 * yaw so the camera moves and turns with the drone.
 */
class CameraManager
{
private:
    Camera3D camera;
    Vector3 positionOffset;
    Vector3 targetOffset;
    Vector3 baseUp;

public:
    /**
     * \brief Sets up a camera with drone-relative offsets and projection mode.
     *
     * \param baseOffset Camera position relative to the drone
     * \param baseTarget Point the camera looks at relative to the drone
     * \param FOV Field of view (degrees for perspective, view height for orthographic)
     * \param cameraType Projection mode (CAMERA_PERSPECTIVE or CAMERA_ORTHOGRAPHIC)
     */
    CameraManager(Vector3 baseOffset, Vector3 baseTarget, float FOV, CameraProjection cameraType);

    /**
     * \brief Moves and rotates the camera to follow the drone.
     *
     * \param dronePosition Drone position in world coordinates
     * \param rotationAngleDegrees Drone yaw angle in degrees
     */
    void update(Vector3 dronePosition, float rotationAngleDegrees);

    /**
     * \brief Returns the current Raylib Camera3D state.
     *
     * \returns Copy of the internal Camera3D struct
     */
    Camera3D getCamera() const;
};