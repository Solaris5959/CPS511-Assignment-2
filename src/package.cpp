#include <raylib.h>
#include <raymath.h>
#include <algorithm>
#include <cmath>

#include "package.h"
#include "config.h"
#include "renderer.h"

using namespace Config;

// Steps an angle back toward 0 by at most maxDelta degrees
static float MoveAngleTowardZero(float angle, float maxDelta)
{
    if (fabsf(angle) <= maxDelta) return 0.0f;
    return angle - ((angle > 0.0f) ? maxDelta : -maxDelta);
}

package::package(Vector3 startingPos, Vector3 boxSize, Texture2D boxTexture, float startingYaw)
    : position(startingPos), size(boxSize), yawAngle(startingYaw), texture(boxTexture)
{
}

Matrix package::getRotationMatrix() const
{
    Matrix rotRoll  = MatrixRotateZ(rollAngle * DEG2RAD);
    Matrix rotPitch = MatrixRotateX(pitchAngle * DEG2RAD);
    Matrix rotYaw   = MatrixRotateY(yawAngle * DEG2RAD);
    return MatrixMultiply(MatrixMultiply(rotRoll, rotPitch), rotYaw);
}

Vector3 package::getWorldHalfExtents() const
{
    Matrix r = getRotationMatrix();
    float hx = size.x * 0.5f;
    float hy = size.y * 0.5f;
    float hz = size.z * 0.5f;

    return {
        hx * fabsf(r.m0) + hy * fabsf(r.m4) + hz * fabsf(r.m8),
        hx * fabsf(r.m1) + hy * fabsf(r.m5) + hz * fabsf(r.m9),
        hx * fabsf(r.m2) + hy * fabsf(r.m6) + hz * fabsf(r.m10)
    };
}

OBB package::getOBB() const
{
    return {
        position,
        {size.x * 0.5f, size.y * 0.5f, size.z * 0.5f},
        yawAngle
    };
}

void package::followDrone(Vector3 dronePos, float dronePitch, float droneRoll, float droneYaw, float yOffset)
{
    pitchAngle = dronePitch;
    rollAngle  = droneRoll;
    yawAngle   = droneYaw;

    // Rotate the under-belly offset with the drone so the box swings with the claws when banking
    Vector3 worldOffset = Vector3Transform({0.0f, yOffset, 0.0f}, getRotationMatrix());
    position = Vector3Add(dronePos, worldOffset);
}

void package::updateFall(float dt, const std::vector<Collider> &colliders, int selfId)
{
    if (!falling) return;

    // Straighten out any leftover pitch/roll if dropped while the drone was tilting
    constexpr float LEVEL_SPEED = 240.0f;
    pitchAngle = MoveAngleTowardZero(pitchAngle, LEVEL_SPEED * dt);
    rollAngle  = MoveAngleTowardZero(rollAngle,  LEVEL_SPEED * dt);

    float curHalfY = getWorldHalfExtents().y;
    float oldY = position.y;
    float targetY = oldY - PACKAGE_FALL_SPEED * dt;
    position.y = targetY;

    OBB curOBB = getOBB();
    float sweptMinY = targetY - curHalfY;
    float sweptMaxY = oldY + curHalfY;

    bool landed = false;
    float landSurfaceY = 0.0f;

    // Check if the package crossed the top of a roof or another package during this step
    for (const auto &c : colliders)
    {
        if (c.type == ColliderType::Package && c.id == selfId) continue;
        if (!OBBOverlapXZ(curOBB, c.obb)) continue;

        float cMinY = c.obb.center.y - c.obb.halfSize.y;
        float cMaxY = c.obb.center.y + c.obb.halfSize.y;
        if (sweptMinY < cMaxY && sweptMaxY > cMinY)
        {
            if (cMaxY <= oldY - curHalfY + 0.05f)
            {
                if (!landed || cMaxY > landSurfaceY)
                {
                    landSurfaceY = cMaxY;
                    landed = true;
                }
            }
        }
    }

    // Check the ground plane at y = 0
    if (position.y - curHalfY <= 0.0f)
    {
        if (!landed || 0.0f > landSurfaceY)
        {
            landSurfaceY = 0.0f;
            landed = true;
        }
    }

    // Settle flat onto whichever surface was hit highest
    if (landed)
    {
        pitchAngle = 0.0f;
        rollAngle  = 0.0f;
        position.y = landSurfaceY + (size.y * 0.5f);
        falling = false;
    }
}

void package::Draw(const Matrix &worldRoot) const
{
    Matrix S = MatrixScale(size.x, size.y, size.z);
    Matrix R = getRotationMatrix();
    Matrix T = MatrixTranslate(position.x, position.y, position.z);
    Matrix pkgLocal = MatrixMultiply(MatrixMultiply(S, R), T);

    DrawModelWithWorldMatrix(packageModel, ParentChild(worldRoot, pkgLocal), lighting, WHITE, &texture);
}