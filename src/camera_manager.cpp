#include "raylib.h"
#include "raymath.h"

#include "camera_manager.h"

CameraManager::CameraManager(Vector3 baseOffset, Vector3 baseTarget, float FOV, CameraProjection cameraType)
{
    positionOffset = baseOffset;
    targetOffset = baseTarget;
    // Perspective uses +Y as up; top-down ortho uses +Z so forward stays at the top of the view
    baseUp = (cameraType == CAMERA_ORTHOGRAPHIC) ? Vector3UnitZ : Vector3UnitY;

    camera = {0};
    camera.fovy = FOV;
    camera.up = baseUp;
    camera.projection = cameraType;
    camera.position = baseOffset;
    camera.target = baseTarget;
}

void CameraManager::update(Vector3 dronePosition, float rotationAngleDegrees)
{
    float angleRadians = rotationAngleDegrees * DEG2RAD;
    Matrix rotation = MatrixRotateY(angleRadians);

    // Rotate the local camera offsets and up vector to match the drone's heading
    Vector3 rotatedPosOffset = Vector3Transform(positionOffset, rotation);
    Vector3 rotatedTargetOffset = Vector3Transform(targetOffset, rotation);
    Vector3 rotatedUp = Vector3Transform(baseUp, rotation);

    camera.position = Vector3Add(dronePosition, rotatedPosOffset);
    camera.target = Vector3Add(dronePosition, rotatedTargetOffset);
    camera.up = rotatedUp;
}

Camera3D CameraManager::getCamera() const
{
    return camera;
}