#pragma once
#include <raylib.h>
#include <cmath>
#include <vector>
#include <raymath.h>
#include <array>
#include "config.h"

enum class ColliderType
{
    Building,
    Wall,
    Warehouse,
    Treeline,
    Package
};

struct Collider
{
    BoundingBox box;
    ColliderType type;
    bool isDeliveryRoof = false; // Reused later for V-key roof delivery checks
    int id = -1;                 // Optional index (e.g., package index to skip self-collision)
};

// AABB expressed as offsets relative to an entity's origin (drone.position)
struct RelativeBox
{
    float minX, maxX;
    float minY, maxY;
    float minZ, maxZ;
};

inline BoundingBox ToWorldBox(Vector3 pos, const RelativeBox &r)
{
    return {
        { pos.x + r.minX, pos.y + r.minY, pos.z + r.minZ },
        { pos.x + r.maxX, pos.y + r.maxY, pos.z + r.maxZ }
    };
}

// Single outer drone box (used against buildings, walls, warehouse, treeline)
inline RelativeBox MakeDroneOuterRelativeBox(float yawDeg)
{
    float rad = yawDeg * DEG2RAD;
    float c = fabsf(cosf(rad));
    float s = fabsf(sinf(rad));
    float halfX = Config::DRONE_LOCAL_HALF_X * c + Config::DRONE_LOCAL_HALF_Z * s;
    float halfZ = Config::DRONE_LOCAL_HALF_X * s + Config::DRONE_LOCAL_HALF_Z * c;

    return { -halfX, halfX, -Config::DRONE_BOTTOM_EXT, Config::DRONE_TOP_EXT, -halfZ, halfZ };
}

// 3-part U-shaped drone box (used against unattached packages)
// [0] = Upper Deck (chassis + rotors), [1] = Left Skid/Jaw, [2] = Right Skid/Jaw
inline std::array<RelativeBox, 3> MakeDronePackageParts(float yawDeg, float grabberExt)
{
    float rad = yawDeg * DEG2RAD;
    float c = fabsf(cosf(rad));
    float s = fabsf(sinf(rad));

    // Part 0: Upper deck (full rotor XZ, sits above the gripper bay)
    float upperHalfX = Config::DRONE_LOCAL_HALF_X * c + Config::DRONE_LOCAL_HALF_Z * s;
    float upperHalfZ = Config::DRONE_LOCAL_HALF_X * s + Config::DRONE_LOCAL_HALF_Z * c;
    RelativeBox upper = {
        -upperHalfX, upperHalfX,
        -Config::DRONE_BELLY_EXT, Config::DRONE_TOP_EXT,
        -upperHalfZ, upperHalfZ
    };

    // Parts 1 & 2: Left/Right skid + inward tooth
    // In local space, each jaw spans X in [legXBase - 0.30, legXBase] -> center = legXBase - 0.15, halfW = 0.15
    float legXBase  = (Config::BODY_WIDTH * 0.5f) + grabberExt;
    float jawLocalX = legXBase - 0.15f;
    float jawLocalHalfX = 0.15f;
    float jawLocalHalfZ = Config::BODY_LENGTH * 0.5f;

    // World-space half-extents of a rotated jaw box
    float jawHalfX = jawLocalHalfX * c + jawLocalHalfZ * s;
    float jawHalfZ = jawLocalHalfX * s + jawLocalHalfZ * c;

    Matrix yawRot = MatrixRotateY(rad);
    Vector3 leftCenter  = Vector3Transform({  jawLocalX, 0.0f, 0.0f }, yawRot);
    Vector3 rightCenter = Vector3Transform({ -jawLocalX, 0.0f, 0.0f }, yawRot);

    RelativeBox leftJaw = {
        leftCenter.x - jawHalfX, leftCenter.x + jawHalfX,
        -Config::DRONE_BOTTOM_EXT, -Config::DRONE_BELLY_EXT,
        leftCenter.z - jawHalfZ, leftCenter.z + jawHalfZ
    };
    RelativeBox rightJaw = {
        rightCenter.x - jawHalfX, rightCenter.x + jawHalfX,
        -Config::DRONE_BOTTOM_EXT, -Config::DRONE_BELLY_EXT,
        rightCenter.z - jawHalfZ, rightCenter.z + jawHalfZ
    };

    return { upper, leftJaw, rightJaw };
}

// Build an AABB from the same center & scale passed to TRS() for cubeModel
inline BoundingBox MakeBoxFromCenterSize(Vector3 center, Vector3 size)
{
    Vector3 half = { size.x * 0.5f, size.y * 0.5f, size.z * 0.5f };
    return {
        { center.x - half.x, center.y - half.y, center.z - half.z },
        { center.x + half.x, center.y + half.y, center.z + half.z }
    };
}

// Yaw-aware asymmetric AABB for the drone
inline BoundingBox MakeDroneBox(Vector3 pos, float yawDeg)
{
    float rad = yawDeg * DEG2RAD;
    float c = fabsf(cosf(rad));
    float s = fabsf(sinf(rad));

    // Exact world-space half-extents of a rotated rectangle in XZ
    float halfX = Config::DRONE_LOCAL_HALF_X * c + Config::DRONE_LOCAL_HALF_Z * s;
    float halfZ = Config::DRONE_LOCAL_HALF_X * s + Config::DRONE_LOCAL_HALF_Z * c;

    return {
        { pos.x - halfX, pos.y - Config::DRONE_BOTTOM_EXT, pos.z - halfZ },
        { pos.x + halfX, pos.y + Config::DRONE_TOP_EXT,    pos.z + halfZ }
    };
}

// Explicit AABB overlap test (strict < / > so flush contact on a roof doesn't block X/Z sliding)
inline bool AABBOverlap(const BoundingBox &a, const BoundingBox &b)
{
    return (a.min.x < b.max.x && a.max.x > b.min.x) &&
           (a.min.y < b.max.y && a.max.y > b.min.y) &&
           (a.min.z < b.max.z && a.max.z > b.min.z);
}

inline bool OverlapsAny(const BoundingBox &box, const std::vector<Collider> &colliders, int ignorePackageId = -1)
{
    for (const auto &c : colliders)
    {
        if (c.type == ColliderType::Package && c.id == ignorePackageId) continue;
        if (AABBOverlap(box, c.box)) return true;
    }
    return false;
}