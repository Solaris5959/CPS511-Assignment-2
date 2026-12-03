#include <raylib.h>
#include <raymath.h>
#include <algorithm>
#include <cmath>

#include "package.h"
#include "config.h"
#include "renderer.h"

using namespace Config;

package::package(Vector3 startingPos, Vector3 boxSize, Color boxColor, float startingYaw)
    : position(startingPos), size(boxSize), yawAngle(startingYaw), color(boxColor)
{
}

OBB package::getOBB() const
{
    return {
        position,
        { size.x * 0.5f, size.y * 0.5f, size.z * 0.5f },
        yawAngle
    };
}

void package::followDrone(Vector3 dronePos, float droneYaw)
{
    // Seat package top flush beneath the drone's chassis struts
    position.x = dronePos.x;
    position.y = dronePos.y - DRONE_BELLY_EXT - (size.y * 0.5f);
    position.z = dronePos.z;
    yawAngle = droneYaw;
}

void package::updateFall(float dt, const std::vector<Collider> &colliders, int selfId)
{
    if (!falling) return;

    float halfY = size.y * 0.5f;
    float oldY = position.y;
    float targetY = oldY - PACKAGE_FALL_SPEED * dt;
    position.y = targetY;

    OBB curOBB = getOBB();
    float sweptMinY = targetY - halfY;
    float sweptMaxY = oldY + halfY;

    bool landed = false;
    for (const auto &c : colliders)
    {
        if (c.type == ColliderType::Package && c.id == selfId) continue;
        if (!OBBOverlapXZ(curOBB, c.obb)) continue;

        float cMinY = c.obb.center.y - c.obb.halfSize.y;
        float cMaxY = c.obb.center.y + c.obb.halfSize.y;
        if (sweptMinY < cMaxY && sweptMaxY > cMinY)
        {
            float landY = cMaxY + halfY;
            if (landY <= oldY + 0.01f)
            {
                position.y = std::max(position.y, landY);
                landed = true;
            }
        }
    }

    // Ground / tarmac plane check (y = 0)
    if (position.y - halfY <= 0.0f)
    {
        position.y = halfY;
        landed = true;
    }

    if (landed) falling = false;
}

void package::Draw(const Matrix &worldRoot) const
{
    Matrix pkgLocal = TRS(position, Vector3UnitY, yawAngle * DEG2RAD, size);
    DrawModelWithWorldMatrix(cubeModel, ParentChild(worldRoot, pkgLocal), lighting, color);
}