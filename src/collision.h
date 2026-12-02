#pragma once
#include <raylib.h>
#include <cmath>
#include <vector>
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