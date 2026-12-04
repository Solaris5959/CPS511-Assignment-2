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

inline float NormalizeAngleDeg(float deg)
{
    deg = fmodf(deg, 360.0f);
    if (deg < 0.0f) deg += 360.0f;
    return deg;
}

inline float ShortestAngleDiffDeg(float fromDeg, float toDeg)
{
    return NormalizeAngleDeg(toDeg - fromDeg + 180.0f) - 180.0f;
}

struct OBB
{
    Vector3 center;
    Vector3 halfSize;
    float yawDeg;
};

struct Collider
{
    OBB obb;
    ColliderType type;
    bool isDeliveryRoof = false;
    int id = -1;
};

inline OBB MakeOBBFromCenterSize(Vector3 center, Vector3 size, float yawDeg = 0.0f)
{
    return {
        center,
        {size.x * 0.5f, size.y * 0.5f, size.z * 0.5f},
        yawDeg
    };
}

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

inline bool OBBOutOfWorldBounds(const OBB &obb)
{
    Vector2 half = GetOBBHalfExtentsXZ(obb);
    return (obb.center.x - half.x < -Config::WORLD_HALF_BOUND ||
            obb.center.x + half.x >  Config::WORLD_HALF_BOUND ||
            obb.center.z - half.y < -Config::WORLD_HALF_BOUND ||
            obb.center.z + half.y >  Config::WORLD_HALF_BOUND);
}

inline bool OBBOverlapY(const OBB &a, const OBB &b)
{
    return (a.center.y - a.halfSize.y < b.center.y + b.halfSize.y) &&
           (a.center.y + a.halfSize.y > b.center.y - b.halfSize.y);
}

inline float Dot2D(Vector2 u, Vector2 v)
{
    return u.x * v.x + u.y * v.y;
}

// 2D SAT overlap check in XZ; writes unit push direction and depth for moving A out of B
inline bool OBBOverlapXZ(const OBB &a, const OBB &b,
                         Vector2 *outPushDir = nullptr, float *outDepth = nullptr)
{
    float radA = a.yawDeg * DEG2RAD, cA = cosf(radA), sA = sinf(radA);
    float radB = b.yawDeg * DEG2RAD, cB = cosf(radB), sB = sinf(radB);

    Vector2 aX = {cA, -sA}, aZ = {sA, cA};
    Vector2 bX = {cB, -sB}, bZ = {sB, cB};
    Vector2 d  = {a.center.x - b.center.x, a.center.z - b.center.z};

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

inline bool OBBOverlap(const OBB &a, const OBB &b,
                       Vector2 *outPushDir = nullptr, float *outDepth = nullptr)
{
    if (!OBBOverlapY(a, b)) return false;
    return OBBOverlapXZ(a, b, outPushDir, outDepth);
}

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

// 3-part drone bounds for package interaction: upper deck, left jaw, right jaw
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

inline void DrawOBBWireframe(const OBB &obb, Color color)
{
    DrawRotatedBoxWireframe(obb.center, obb.halfSize, MatrixRotateY(obb.yawDeg * DEG2RAD), color);
}