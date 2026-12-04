#pragma once
#include <raylib.h>
#include <raymath.h>
#include <array>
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

// Keeps any angle wrapped cleanly between 0 and 360 degrees
inline float NormalizeAngleDeg(float deg)
{
    deg = fmodf(deg, 360.0f);
    if (deg < 0.0f) deg += 360.0f;
    return deg;
}

// Finds the shortest signed turn (from -180 to +180 degrees) between two angles
inline float ShortestAngleDiffDeg(float fromDeg, float toDeg)
{
    return NormalizeAngleDeg(toDeg - fromDeg + 180.0f) - 180.0f;
}

// Upright collision box that can turn left/right (yaw) around the Y axis
struct OBB
{
    Vector3 center;
    Vector3 halfSize;
    float yawDeg;
};

// Single solid object in the world used for collision and roof delivery checks
struct Collider
{
    OBB obb;
    ColliderType type;
    bool isDeliveryRoof = false;
    int id = -1;
};

// Creates an OBB from a box's center point, full width/height/depth, and yaw
inline OBB MakeOBBFromCenterSize(Vector3 center, Vector3 size, float yawDeg = 0.0f)
{
    return {
        center,
        {size.x * 0.5f, size.y * 0.5f, size.z * 0.5f},
        yawDeg
    };
}

// Gets how far a rotated box stretches along world X and Z (used for map edge limits)
inline Vector2 GetOBBHalfExtentsXZ(const OBB &obb)
{
    float rad = obb.yawDeg * DEG2RAD;
    float c = fabsf(cosf(rad));
    float s = fabsf(sinf(rad));
    return {
        obb.halfSize.x * c + obb.halfSize.z * s,
        obb.halfSize.x * s + obb.halfSize.z * c
    };
}

// Returns true if any corner of the box goes past the 64x64 map border
inline bool OBBOutOfWorldBounds(const OBB &obb)
{
    Vector2 half = GetOBBHalfExtentsXZ(obb);
    return (obb.center.x - half.x < -Config::WORLD_HALF_BOUND ||
            obb.center.x + half.x >  Config::WORLD_HALF_BOUND ||
            obb.center.z - half.y < -Config::WORLD_HALF_BOUND ||
            obb.center.z + half.y >  Config::WORLD_HALF_BOUND);
}

// Checks if two boxes overlap in height (just touching does not count as overlapping)
inline bool OBBOverlapY(const OBB &a, const OBB &b)
{
    return (a.center.y - a.halfSize.y < b.center.y + b.halfSize.y) &&
           (a.center.y + a.halfSize.y > b.center.y - b.halfSize.y);
}

// Simple 2D dot product helper for ground-plane math
inline float Dot2D(Vector2 u, Vector2 v)
{
    return u.x * v.x + u.y * v.y;
}

// Checks if two rotated boxes overlap on the ground plane (XZ).
// If they do, optionally outputs the shortest direction and distance to push box A out of box B.
inline bool OBBOverlapXZ(const OBB &a, const OBB &b,
                         Vector2 *outPushDir = nullptr, float *outDepth = nullptr)
{
    float radA = a.yawDeg * DEG2RAD, cA = cosf(radA), sA = sinf(radA);
    float radB = b.yawDeg * DEG2RAD, cB = cosf(radB), sB = sinf(radB);

    Vector2 aX = {cA, -sA}, aZ = {sA, cA};
    Vector2 bX = {cB, -sB}, bZ = {sB, cB};
    Vector2 d  = {a.center.x - b.center.x, a.center.z - b.center.z};

    // Test both boxes' local side directions to look for a gap between them
    Vector2 axes[4] = {aX, aZ, bX, bZ};
    float minOverlap = 1e9f;
    Vector2 bestAxis = {0.0f, 0.0f};

    for (const Vector2 &u : axes)
    {
        float dist = Dot2D(d, u);
        float rA = a.halfSize.x * fabsf(Dot2D(aX, u)) + a.halfSize.z * fabsf(Dot2D(aZ, u));
        float rB = b.halfSize.x * fabsf(Dot2D(bX, u)) + b.halfSize.z * fabsf(Dot2D(bZ, u));
        float overlap = (rA + rB) - fabsf(dist);

        if (overlap <= 0.0f) return false;

        if (overlap < minOverlap)
        {
            minOverlap = overlap;
            float sign = (dist < 0.0f) ? -1.0f : 1.0f;
            bestAxis = {u.x * sign, u.y * sign};
        }
    }

    if (outPushDir) *outPushDir = bestAxis;
    if (outDepth)   *outDepth   = minOverlap;
    return true;
}

// Full 3D overlap check (must overlap both in height and on the ground plane)
inline bool OBBOverlap(const OBB &a, const OBB &b,
                       Vector2 *outPushDir = nullptr, float *outDepth = nullptr)
{
    if (!OBBOverlapY(a, b)) return false;
    return OBBOverlapXZ(a, b, outPushDir, outDepth);
}

// Builds one outer collision box around the whole drone (used against buildings, walls, and trees)
inline OBB MakeDroneOuterOBB(Vector3 pos, float yawDeg)
{
    float centerY = pos.y + (Config::DRONE_TOP_EXT - Config::DRONE_BOTTOM_EXT) * 0.5f;
    float halfY   = (Config::DRONE_TOP_EXT + Config::DRONE_BOTTOM_EXT) * 0.5f;
    return {
        {pos.x, centerY, pos.z},
        {Config::DRONE_LOCAL_HALF_X, halfY, Config::DRONE_LOCAL_HALF_Z},
        yawDeg
    };
}

// Builds 3 smaller boxes around the drone's upper body and left/right claws
// so packages can fit into the empty space between the open claws
inline std::array<OBB, 3> MakeDronePackageOBBs(Vector3 pos, float yawDeg, float grabberExt)
{
    float rad = yawDeg * DEG2RAD;
    float c = cosf(rad), s = sinf(rad);

    float upperCenterY = pos.y + (Config::DRONE_TOP_EXT - Config::DRONE_BELLY_EXT) * 0.5f;
    float upperHalfY   = (Config::DRONE_TOP_EXT + Config::DRONE_BELLY_EXT) * 0.5f;
    OBB upper = {
        {pos.x, upperCenterY, pos.z},
        {Config::DRONE_LOCAL_HALF_X, upperHalfY, Config::DRONE_LOCAL_HALF_Z},
        yawDeg
    };

    float legXBase   = (Config::BODY_WIDTH * 0.5f) + grabberExt;
    float jawLocalX  = legXBase - 0.15f;
    float jawCenterY = pos.y - (Config::DRONE_BOTTOM_EXT + Config::DRONE_BELLY_EXT) * 0.5f;
    float jawHalfY   = (Config::DRONE_BOTTOM_EXT - Config::DRONE_BELLY_EXT) * 0.5f;
    Vector3 jawHalf  = {0.15f, jawHalfY, Config::BODY_LENGTH * 0.5f};

    OBB leftJaw  = {{pos.x + jawLocalX * c, jawCenterY, pos.z - jawLocalX * s}, jawHalf, yawDeg};
    OBB rightJaw = {{pos.x - jawLocalX * c, jawCenterY, pos.z + jawLocalX * s}, jawHalf, yawDeg};

    return {upper, leftJaw, rightJaw};
}

// Draws the 12 wireframe edges of a 3D box using any rotation matrix
inline void DrawRotatedBoxWireframe(Vector3 center, Vector3 halfSize, const Matrix &rot, Color color)
{
    Vector3 ax = Vector3Scale(Vector3Transform({1.0f, 0.0f, 0.0f}, rot), halfSize.x);
    Vector3 ay = Vector3Scale(Vector3Transform({0.0f, 1.0f, 0.0f}, rot), halfSize.y);
    Vector3 az = Vector3Scale(Vector3Transform({0.0f, 0.0f, 1.0f}, rot), halfSize.z);

    Vector3 pts[8];
    int k = 0;
    for (int sy : {-1, 1})
    {
        for (int sz : {-1, 1})
        {
            for (int sx : {-1, 1})
            {
                pts[k++] = Vector3Add(
                    center,
                    Vector3Add(
                        Vector3Scale(ax, (float)sx),
                        Vector3Add(Vector3Scale(ay, (float)sy), Vector3Scale(az, (float)sz))));
            }
        }
    }

    const int edges[12][2] = {
        {0, 1}, {1, 3}, {3, 2}, {2, 0},
        {4, 5}, {5, 7}, {7, 6}, {6, 4},
        {0, 4}, {1, 5}, {2, 6}, {3, 7}
    };
    for (const auto &e : edges)
    {
        DrawLine3D(pts[e[0]], pts[e[1]], color);
    }
}

// Draws the wireframe outline of an upright OBB for debugging
inline void DrawOBBWireframe(const OBB &obb, Color color)
{
    DrawRotatedBoxWireframe(obb.center, obb.halfSize, MatrixRotateY(obb.yawDeg * DEG2RAD), color);
}