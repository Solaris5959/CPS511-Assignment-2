#include <raylib.h>
#include <raymath.h>
#include <rlgl.h>
#include <algorithm>
#include <cmath>

#include "drone.h"
#include "config.h"
#include "renderer.h"
#include "collision.h"

using namespace Config;

Drone::Drone(Vector3 startPosition)
{
    position = startPosition;
    position.y += DRONE_FLOOR;
    rotorSpeed = ROTOR_OFF_SPEED;
    velocity = Vector3Zero();
    onState = false;
}

float Drone::getYawAngle()
{
    return yawAngle;
}

float Drone::getPitchAngle()
{
    return pitchAngle;
}

float Drone::getRollAngle()
{
    return rollAngle;
}

Vector3 Drone::getPosition()
{
    return position;
}

void Drone::addVelocity(Vector3 acceleration)
{
    float rotateAngleRadians = yawAngle * DEG2RAD;
    Matrix rotation = MatrixRotateY(rotateAngleRadians);
    Vector3 worldAcceleration = Vector3Transform(acceleration, rotation);
    velocity = Vector3Add(velocity, worldAcceleration);
}

void Drone::yaw(float deltaAngle)
{
    yawAngle = NormalizeAngleDeg(yawAngle + deltaAngle);
}

bool Drone::shouldIgnorePackage(int pkgId) const
{
    return (pkgId == heldPackageId) || (pkgId == justReleasedPackageId);
}

bool Drone::getCarriedOBBAt(Vector3 pos, float yawDeg, const std::vector<package> &packages, OBB &outOBB) const
{
    if (heldPackageId < 0 || heldPackageId >= (int)packages.size()) return false;
    Vector3 sz = packages[heldPackageId].getSize();
    outOBB = {
        {pos.x, pos.y + heldOffsetY, pos.z},
        {sz.x * 0.5f, sz.y * 0.5f, sz.z * 0.5f},
        yawDeg
    };
    return true;
}

bool Drone::collidesWithWorld(Vector3 pos, float yawDeg, float grabberExt,
                              const std::vector<Collider> &colliders,
                              const std::vector<package> &packages) const
{
    OBB outer = MakeDroneOuterOBB(pos, yawDeg);
    auto parts = MakeDronePackageOBBs(pos, yawDeg, grabberExt);
    OBB carried = {};
    bool hasCarried = getCarriedOBBAt(pos, yawDeg, packages, carried);

    for (const auto &c : colliders)
    {
        if (c.type == ColliderType::Package)
        {
            if (shouldIgnorePackage(c.id)) continue;
            if (hasCarried && OBBOverlap(carried, c.obb)) return true;
            if (!OBBOverlap(outer, c.obb)) continue;
            for (const auto &p : parts)
            {
                if (OBBOverlap(p, c.obb)) return true;
            }
        }
        else
        {
            if (OBBOverlap(outer, c.obb)) return true;
            if (hasCarried && OBBOverlap(carried, c.obb)) return true;
        }
    }
    return false;
}

int Drone::findDetectedPackage(const std::vector<package> &packages) const
{
    if (heldPackageId != -1) return -1;

    float rad = yawAngle * DEG2RAD;
    float c = cosf(rad);
    float s = sinf(rad);

    // Inner face of each grabber tooth sits at +/-(0.075 + grabberExtension)
    float jawInnerX = 0.075f + grabberExtension;
    float jawHalfZ  = (BODY_LENGTH * 0.5f) + DETECT_Z_MARGIN;

    int bestId = -1;
    float bestDistSq = 1e9f;

    for (int i = 0; i < (int)packages.size(); ++i)
    {
        if (packages[i].isAttached() || packages[i].isFalling()) continue;

        Vector3 pkgPos = packages[i].getPosition();
        Vector3 pkgSize = packages[i].getSize();
        float pkgTop = pkgPos.y + pkgSize.y * 0.5f;

        if (position.y <= pkgPos.y) continue;
        if ((position.y - pkgTop) > DETECT_MAX_HEIGHT) continue;

        // Transform package offset into drone-local XZ
        float dx = pkgPos.x - position.x;
        float dz = pkgPos.z - position.z;
        float localX = dx * c - dz * s;
        float localZ = dx * s + dz * c;

        // Project package half-width onto drone local X (handles rotated packages)
        float relRad = (packages[i].getYawAngle() - yawAngle) * DEG2RAD;
        float pkgHalfX = (pkgSize.x * 0.5f) * fabsf(cosf(relRad)) +
                         (pkgSize.z * 0.5f) * fabsf(sinf(relRad));

        if (fabsf(localX) + pkgHalfX > jawInnerX) continue;
        if (fabsf(localZ) > jawHalfZ) continue;

        float distSq = dx * dx + dz * dz;
        if (distSq < bestDistSq)
        {
            bestDistSq = distSq;
            bestId = i;
        }
    }
    return bestId;
}

DropStatus Drone::getDropStatus(const std::vector<package> &packages,
                                const std::vector<Collider> &colliders) const
{
    if (heldPackageId < 0 || heldPackageId >= (int)packages.size())
        return DropStatus::NotCarrying;

    const package &pkg = packages[heldPackageId];
    Vector3 pkgPos = pkg.getPosition();
    Vector3 pkgHalf = pkg.getWorldHalfExtents();
    float pkgBottomY = pkgPos.y - pkgHalf.y;

    bool overAnyRoof = false;
    for (const auto &c : colliders)
    {
        if (!c.isDeliveryRoof) continue;

        bool insideX = (pkgPos.x - pkgHalf.x >= c.obb.center.x - c.obb.halfSize.x) &&
                       (pkgPos.x + pkgHalf.x <= c.obb.center.x + c.obb.halfSize.x);
        bool insideZ = (pkgPos.z - pkgHalf.z >= c.obb.center.z - c.obb.halfSize.z) &&
                       (pkgPos.z + pkgHalf.z <= c.obb.center.z + c.obb.halfSize.z);
        if (!insideX || !insideZ) continue;

        overAnyRoof = true;
        float roofTopY = c.obb.center.y + c.obb.halfSize.y;
        if (pkgBottomY >= roofTopY + MIN_RELEASE_HEIGHT)
            return DropStatus::Ready;
    }

    return overAnyRoof ? DropStatus::TooLow : DropStatus::NotOverRoof;
}

void Drone::beginAutoGrab(int pkgId, const std::vector<package> &packages)
{
    const package &pkg = packages[pkgId];
    Vector3 pkgPos = pkg.getPosition();
    Vector3 pkgSize = pkg.getSize();
    float pkgTop = pkgPos.y + pkgSize.y * 0.5f;

    targetPackageId = pkgId;
    justReleasedPackageId = -1;
    grabTargetX = pkgPos.x;
    grabTargetZ = pkgPos.z;

    // Pick closest 180-degree alignment with the package sides
    float yawA = NormalizeAngleDeg(pkg.getYawAngle());
    float yawB = NormalizeAngleDeg(pkg.getYawAngle() + 180.0f);
    float diffA = fabsf(ShortestAngleDiffDeg(yawAngle, yawA));
    float diffB = fabsf(ShortestAngleDiffDeg(yawAngle, yawB));
    grabTargetYaw = (diffA <= diffB) ? yawA : yawB;

    // Descend until belly meets package top without pushing skids below ground
    grabTargetY = std::max(DRONE_FLOOR, pkgTop + DRONE_BELLY_EXT);

    // Target jaw extension flush with the package left/right faces
    grabTargetExt = std::clamp((pkgSize.x * 0.5f) - 0.075f + 0.002f, GRABBER_MIN_EXT, GRABBER_MAX_EXT);

    onState = true;
    velocity = Vector3Zero();
    grabState = GrabState::Aligning;
}

void Drone::updateAutoGrab(float dt, std::vector<package> &packages, const std::vector<Collider> &colliders)
{
    if (targetPackageId < 0 || targetPackageId >= (int)packages.size())
    {
        grabState = GrabState::Idle;
        targetPackageId = -1;
        return;
    }

    // Keep rotors spinning and level out tilt during auto-grab
    rotorSpeed += (ROTOR_NORMAL_SPEED - rotorSpeed) * 3.0f * dt;
    rotorAngle = NormalizeAngleDeg(rotorAngle + rotorSpeed * dt);
    pitchAngle += (0.0f - pitchAngle) * std::min(1.0f, 8.0f * dt);
    rollAngle  += (0.0f - rollAngle)  * std::min(1.0f, 8.0f * dt);

    const package &pkg = packages[targetPackageId];
    float pkgTop = pkg.getPosition().y + pkg.getSize().y * 0.5f;

    if (grabState == GrabState::Aligning)
    {
        float dx = grabTargetX - position.x;
        float dz = grabTargetZ - position.z;
        float distXZ = sqrtf(dx * dx + dz * dz);
        float maxStepXZ = AUTO_MOVE_SPEED * dt;

        float nextX = position.x;
        float nextZ = position.z;
        if (distXZ <= maxStepXZ)
        {
            nextX = grabTargetX;
            nextZ = grabTargetZ;
        }
        else
        {
            nextX += (dx / distXZ) * maxStepXZ;
            nextZ += (dz / distXZ) * maxStepXZ;
        }

        float dYaw = ShortestAngleDiffDeg(yawAngle, grabTargetYaw);
        float maxStepYaw = AUTO_YAW_SPEED * dt;
        float nextYaw = (fabsf(dYaw) <= maxStepYaw)
            ? grabTargetYaw
            : NormalizeAngleDeg(yawAngle + ((dYaw > 0.0f) ? maxStepYaw : -maxStepYaw));

        float safeOpenExt = std::clamp(grabTargetExt + 0.12f, GRABBER_MIN_EXT, GRABBER_MAX_EXT);
        if (grabberExtension < safeOpenExt)
        {
            grabberExtension = std::min(safeOpenExt, grabberExtension + GRABBER_SPEED * dt);
        }

        // Lift slightly if already low and angled so jaws clear package corners while rotating
        Vector3 candPos = {nextX, position.y, nextZ};
        if (collidesWithWorld(candPos, nextYaw, grabberExtension, colliders, packages))
        {
            float clearY = pkgTop + DRONE_BOTTOM_EXT + 0.08f;
            if (position.y < clearY)
            {
                position.y = std::min(clearY, position.y + AUTO_DESCEND_SPEED * dt);
                return;
            }
            grabState = GrabState::Idle;
            targetPackageId = -1;
            return;
        }

        position.x = nextX;
        position.z = nextZ;
        yawAngle = nextYaw;

        if (distXZ <= 0.005f && fabsf(dYaw) <= 0.25f)
        {
            position.x = grabTargetX;
            position.z = grabTargetZ;
            yawAngle = grabTargetYaw;
            grabState = GrabState::Descending;
        }
    }
    else if (grabState == GrabState::Descending)
    {
        float stepY = AUTO_DESCEND_SPEED * dt;
        float nextY = std::max(grabTargetY, position.y - stepY);

        if (collidesWithWorld({position.x, nextY, position.z}, yawAngle, grabberExtension, colliders, packages))
        {
            grabState = GrabState::Closing;
            return;
        }

        position.y = nextY;
        if (position.y <= grabTargetY + 0.005f)
        {
            position.y = grabTargetY;
            grabState = GrabState::Closing;
        }
    }
    else if (grabState == GrabState::Closing)
    {
        float nextExt = std::max(grabTargetExt, grabberExtension - GRABBER_SPEED * dt);

        bool hitContact = collidesWithWorld(position, yawAngle, nextExt, colliders, packages);
        if (!hitContact)
        {
            grabberExtension = nextExt;
        }

        if (hitContact || grabberExtension <= grabTargetExt + 0.002f)
        {
            if (!hitContact) grabberExtension = grabTargetExt;

            pitchAngle = 0.0f;
            rollAngle  = 0.0f;
            heldPackageId = targetPackageId;
            heldOffsetY = packages[heldPackageId].getPosition().y - position.y;
            packages[heldPackageId].setAttached(true);
            packages[heldPackageId].followDrone(position, pitchAngle, rollAngle, yawAngle, heldOffsetY);

            targetPackageId = -1;
            detectedPackageId = -1;
            grabState = GrabState::Idle;
        }
    }
}

void Drone::resetToOrigin(std::vector<package> &packages)
{
    if (heldPackageId >= 0 && heldPackageId < (int)packages.size())
    {
        packages[heldPackageId].startFall();
    }

    position = {DRONE_SPAWN_POS.x, DRONE_FLOOR, DRONE_SPAWN_POS.z};
    velocity = Vector3Zero();
    yawAngle = 0.0f;
    pitchAngle = 0.0f;
    rollAngle = 0.0f;
    grabberExtension = 0.2f;
    rotorSpeed = ROTOR_OFF_SPEED;
    onState = false;

    grabState = GrabState::Idle;
    detectedPackageId = -1;
    targetPackageId = -1;
    heldPackageId = -1;
    justReleasedPackageId = -1;
    heldOffsetY = 0.0f;
}

void Drone::update(std::vector<package> &packages, const std::vector<Collider> &colliders)
{
    float dt = std::min(GetFrameTime(), 0.05f);

    if (IsKeyPressed(KEY_F1) || IsKeyPressed(KEY_HOME))
    {
        resetToOrigin(packages);
        return;
    }

    // Re-enable collision with a recently released package once it drops clear of the drone
    if (justReleasedPackageId >= 0 && justReleasedPackageId < (int)packages.size())
    {
        if (!OBBOverlap(MakeDroneOuterOBB(position, yawAngle), packages[justReleasedPackageId].getOBB()))
        {
            justReleasedPackageId = -1;
        }
    }

    if (grabState != GrabState::Idle)
    {
        updateAutoGrab(dt, packages, colliders);
        return;
    }

    if (IsKeyPressed(KEY_SPACE))
        onState = !onState;

    // Manual gripper widening/narrowing (locked while carrying a package)
    if (heldPackageId == -1)
    {
        float prevExt = grabberExtension;
        if (IsKeyDown(KEY_Z)) grabberExtension += GRABBER_SPEED * dt;
        if (IsKeyDown(KEY_X)) grabberExtension -= GRABBER_SPEED * dt;
        grabberExtension = std::clamp(grabberExtension, GRABBER_MIN_EXT, GRABBER_MAX_EXT);

        if (grabberExtension != prevExt &&
            collidesWithWorld(position, yawAngle, grabberExtension, colliders, packages))
        {
            grabberExtension = prevExt;
        }
    }

    detectedPackageId = findDetectedPackage(packages);

    // G key: start auto-grab on detected package
    if (IsKeyPressed(KEY_G) && detectedPackageId != -1)
    {
        beginAutoGrab(detectedPackageId, packages);
        return;
    }

    // V key: drop carried package when over a delivery roof from minimum release height
    if (IsKeyPressed(KEY_V) && getDropStatus(packages, colliders) == DropStatus::Ready)
    {
        justReleasedPackageId = heldPackageId;
        packages[heldPackageId].startFall();
        heldPackageId = -1;
        heldOffsetY = 0.0f;
        grabberExtension = std::clamp(grabberExtension + 0.15f, GRABBER_MIN_EXT, GRABBER_MAX_EXT);
    }

    float targetRotorSpeed = ROTOR_OFF_SPEED;

    if (onState)
    {
        Vector3 inputDir = {0.0f, 0.0f, 0.0f};
        targetRotorSpeed = ROTOR_NORMAL_SPEED;

        if (IsKeyDown(KEY_W)) inputDir.z += 1.0f;
        if (IsKeyDown(KEY_S)) inputDir.z -= 1.0f;
        if (IsKeyDown(KEY_A)) inputDir.x += 1.0f;
        if (IsKeyDown(KEY_D)) inputDir.x -= 1.0f;

        if (IsKeyDown(KEY_R))
        {
            inputDir.y += 1.0f;
            targetRotorSpeed = ROTOR_FAST_SPEED;
        }
        if (IsKeyDown(KEY_F))
        {
            inputDir.y -= 1.0f;
            targetRotorSpeed = ROTOR_SLOW_SPEED;
        }

        if (Vector3Length(inputDir) > 0.0f)
        {
            inputDir = Vector3Scale(inputDir, SPEED_INCREMENT * dt);
            addVelocity(inputDir);
        }

        float prevYaw = yawAngle;
        if (IsKeyDown(KEY_Q)) yaw(YAW_SPEED * dt);
        if (IsKeyDown(KEY_E)) yaw(-YAW_SPEED * dt);

        if (yawAngle != prevYaw)
        {
            OBB rotatedOuter = MakeDroneOuterOBB(position, yawAngle);
            if (OBBOutOfWorldBounds(rotatedOuter) ||
                collidesWithWorld(position, yawAngle, grabberExtension, colliders, packages))
            {
                yawAngle = prevYaw;
            }
        }
    }
    else
    {
        velocity.y -= G * dt;
    }

    rotorSpeed += (targetRotorSpeed - rotorSpeed) * 3.0f * dt;

    updatePosition(colliders, packages);

    if (heldPackageId >= 0 && heldPackageId < (int)packages.size())
    {
        packages[heldPackageId].followDrone(position, pitchAngle, rollAngle, yawAngle, heldOffsetY);
    }
}

void Drone::updatePosition(const std::vector<Collider> &colliders, const std::vector<package> &packages)
{
    float dt = std::min(GetFrameTime(), 0.05f);
    constexpr float SKIN_EPS    = 0.001f;
    constexpr float MAX_SUBSTEP = 0.07f;

    rotorAngle = NormalizeAngleDeg(rotorAngle + rotorSpeed * dt);

    float currentSpeed = Vector3Length(velocity);
    if (onState && currentSpeed > MAX_SPEED)
        velocity = Vector3Scale(velocity, MAX_SPEED / currentSpeed);
    if (currentSpeed < 0.05f)
        velocity = Vector3Zero();

    Matrix invYaw = MatrixRotateY(-yawAngle * DEG2RAD);
    Vector3 localVelocity = Vector3Transform(velocity, invYaw);

    pitchAngle = std::clamp((localVelocity.z / MAX_SPEED) * MAX_PITCH, -MAX_PITCH, MAX_PITCH);
    rollAngle  = std::clamp(-(localVelocity.x / MAX_SPEED) * MAX_ROLL, -MAX_ROLL, MAX_ROLL);

    // Account for carried packages that extend below the skids
    OBB carriedTmp = {};
    bool hasCarried = getCarriedOBBAt(position, yawAngle, packages, carriedTmp);
    float effectiveFloor = DRONE_BOTTOM_EXT;
    float carriedRelMinY = 0.0f;
    float carriedRelMaxY = 0.0f;
    if (hasCarried)
    {
        carriedRelMinY = heldOffsetY - carriedTmp.halfSize.y;
        carriedRelMaxY = heldOffsetY + carriedTmp.halfSize.y;
        effectiveFloor = std::max(DRONE_BOTTOM_EXT, -carriedRelMinY);
    }

    /* Vertical Collision (Ground, Roofs, Warehouse, Packages) */
    float dy = velocity.y * dt;
    if (dy != 0.0f)
    {
        float oldY = position.y;
        float targetY = oldY + dy;
        position.y = targetY;

        bool hit = false;
        auto snapYInterval = [&](float relMinY, float relMaxY, float boxMinY, float boxMaxY)
        {
            float sweptMinY = std::min(oldY, targetY) + relMinY;
            float sweptMaxY = std::max(oldY, targetY) + relMaxY;
            if (sweptMinY < boxMaxY && sweptMaxY > boxMinY)
            {
                hit = true;
                float snapY = (dy > 0.0f)
                    ? (boxMinY - relMaxY - SKIN_EPS)
                    : (boxMaxY - relMinY + SKIN_EPS);
                if (dy > 0.0f) position.y = std::min(position.y, std::max(oldY, snapY));
                else           position.y = std::max(position.y, std::min(oldY, snapY));
            }
        };

        OBB outer = MakeDroneOuterOBB(position, yawAngle);
        auto pkgParts = MakeDronePackageOBBs(position, yawAngle, grabberExtension);
        OBB carried = {};
        if (hasCarried) getCarriedOBBAt(position, yawAngle, packages, carried);

        for (const auto &c : colliders)
        {
            float cMinY = c.obb.center.y - c.obb.halfSize.y;
            float cMaxY = c.obb.center.y + c.obb.halfSize.y;

            if (c.type == ColliderType::Package)
            {
                if (shouldIgnorePackage(c.id)) continue;
                if (hasCarried && OBBOverlapXZ(carried, c.obb))
                    snapYInterval(carriedRelMinY, carriedRelMaxY, cMinY, cMaxY);
                if (!OBBOverlapXZ(outer, c.obb)) continue;
                for (const auto &part : pkgParts)
                {
                    if (OBBOverlapXZ(part, c.obb))
                    {
                        float relMinY = (part.center.y - position.y) - part.halfSize.y;
                        float relMaxY = (part.center.y - position.y) + part.halfSize.y;
                        snapYInterval(relMinY, relMaxY, cMinY, cMaxY);
                    }
                }
            }
            else
            {
                if (OBBOverlapXZ(outer, c.obb))
                    snapYInterval(-DRONE_BOTTOM_EXT, DRONE_TOP_EXT, cMinY, cMaxY);
                if (hasCarried && OBBOverlapXZ(carried, c.obb))
                    snapYInterval(carriedRelMinY, carriedRelMaxY, cMinY, cMaxY);
            }
        }

        if (position.y < effectiveFloor)
        {
            position.y = effectiveFloor;
            hit = true;
        }

        if (collidesWithWorld(position, yawAngle, grabberExtension, colliders, packages))
        {
            position.y = oldY;
            hit = true;
        }
        if (hit) velocity.y = 0.0f;
    }

    if (position.y < effectiveFloor)
    {
        position.y = effectiveFloor;
        velocity.y = 0.0f;
    }

    /* Horizontal Collision (Sub-Stepped 2D SAT MTV) */
    float totalDistXZ = sqrtf(velocity.x * velocity.x + velocity.z * velocity.z) * dt;
    if (totalDistXZ > 0.0f)
    {
        int subSteps = std::max(1, (int)ceilf(totalDistXZ / MAX_SUBSTEP));
        float subDt = dt / (float)subSteps;

        for (int step = 0; step < subSteps; ++step)
        {
            float stepStartX = position.x;
            float stepStartZ = position.z;

            position.x += velocity.x * subDt;
            position.z += velocity.z * subDt;

            for (int iter = 0; iter < 4; ++iter)
            {
                bool anyPush = false;
                OBB outer = MakeDroneOuterOBB(position, yawAngle);
                auto pkgParts = MakeDronePackageOBBs(position, yawAngle, grabberExtension);
                OBB carried = {};
                if (hasCarried) getCarriedOBBAt(position, yawAngle, packages, carried);

                auto refreshBoxes = [&]()
                {
                    outer = MakeDroneOuterOBB(position, yawAngle);
                    pkgParts = MakeDronePackageOBBs(position, yawAngle, grabberExtension);
                    if (hasCarried) getCarriedOBBAt(position, yawAngle, packages, carried);
                };

                auto applyPush = [&](Vector2 pushDir, float depth)
                {
                    position.x += pushDir.x * (depth + SKIN_EPS);
                    position.z += pushDir.y * (depth + SKIN_EPS);
                    float vDotN = velocity.x * pushDir.x + velocity.z * pushDir.y;
                    if (vDotN < 0.0f)
                    {
                        velocity.x -= vDotN * pushDir.x;
                        velocity.z -= vDotN * pushDir.y;
                    }
                    anyPush = true;
                    refreshBoxes();
                };

                for (const auto &c : colliders)
                {
                    Vector2 pushDir = {0.0f, 0.0f};
                    float depth = 0.0f;

                    if (c.type == ColliderType::Package)
                    {
                        if (shouldIgnorePackage(c.id)) continue;
                        if (hasCarried && OBBOverlap(carried, c.obb, &pushDir, &depth))
                            applyPush(pushDir, depth);
                        if (!OBBOverlap(outer, c.obb)) continue;
                        for (const auto &part : pkgParts)
                        {
                            if (OBBOverlap(part, c.obb, &pushDir, &depth))
                                applyPush(pushDir, depth);
                        }
                    }
                    else
                    {
                        if (OBBOverlap(outer, c.obb, &pushDir, &depth))
                            applyPush(pushDir, depth);
                        if (hasCarried && OBBOverlap(carried, c.obb, &pushDir, &depth))
                            applyPush(pushDir, depth);
                    }
                }

                Vector2 halfXZ = GetOBBHalfExtentsXZ(outer);
                float minX = -WORLD_HALF_BOUND + halfXZ.x + SKIN_EPS;
                float maxX =  WORLD_HALF_BOUND - halfXZ.x - SKIN_EPS;
                float minZ = -WORLD_HALF_BOUND + halfXZ.y + SKIN_EPS;
                float maxZ =  WORLD_HALF_BOUND - halfXZ.y - SKIN_EPS;

                if (position.x < minX) { position.x = minX; if (velocity.x < 0.0f) velocity.x = 0.0f; anyPush = true; }
                if (position.x > maxX) { position.x = maxX; if (velocity.x > 0.0f) velocity.x = 0.0f; anyPush = true; }
                if (position.z < minZ) { position.z = minZ; if (velocity.z < 0.0f) velocity.z = 0.0f; anyPush = true; }
                if (position.z > maxZ) { position.z = maxZ; if (velocity.z > 0.0f) velocity.z = 0.0f; anyPush = true; }

                if (!anyPush) break;
            }

            OBB finalOuter = MakeDroneOuterOBB(position, yawAngle);
            if (OBBOutOfWorldBounds(finalOuter) ||
                collidesWithWorld(position, yawAngle, grabberExtension, colliders, packages))
            {
                position.x = stepStartX;
                position.z = stepStartZ;
                velocity.x = 0.0f;
                velocity.z = 0.0f;
                break;
            }
        }
    }

    float decayMultiplier = powf(PRESERVED_VELOCITY, dt);
    velocity = Vector3Scale(velocity, decayMultiplier);

    if (!onState)
        velocity.y = (velocity.y / decayMultiplier);
}

void Drone::Draw(bool grabbersOnly)
{
    Matrix rotPitch = MatrixRotateX(pitchAngle * DEG2RAD);
    Matrix rotRoll  = MatrixRotateZ(rollAngle * DEG2RAD);
    Matrix rotYaw   = MatrixRotateY(yawAngle * DEG2RAD);

    Matrix combinedRotation = MatrixMultiply(MatrixMultiply(rotRoll, rotPitch), rotYaw);
    Matrix translation = MatrixTranslate(position.x, position.y, position.z);
    Matrix droneWorld = MatrixMultiply(combinedRotation, translation);

    DrawGrabbers(droneWorld, grabberExtension);
    if (!grabbersOnly)
    {
        DrawChassis(droneWorld);
        DrawExoFrame(droneWorld);
        DrawArmsAndRotors(droneWorld);
    }
}

void Drone::DrawChassis(const Matrix &droneWorld)
{
    Matrix droneBodyWorld = ParentChild(
        droneWorld,
        TRS(Vector3Zero(), Vector3UnitY, 0.0f, {BODY_WIDTH, BODY_HEIGHT, BODY_LENGTH}));

    DrawModelWithWorldMatrix(droneBodyBaseModel, droneBodyWorld, lighting, COLOUR_CHASSIS);
    DrawModelWithWorldMatrix(droneTopFaceModel,  droneBodyWorld, lighting, WHITE, &droneTopDecalTex);
    DrawModelWithWorldMatrix(droneRearFaceModel, droneBodyWorld, lighting, WHITE, &droneRearDecalTex);

    Matrix droneHeadLocal = TRS(
        {0, 0, BODY_LENGTH / 2 + 0.15f},
        Vector3UnitY, 0,
        {0.65f, 0.5f, 0.3f});

    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, droneHeadLocal), lighting, COLOUR_ACCENT);
}

void Drone::DrawExoFrame(const Matrix &droneWorld)
{
    float cx = (BODY_WIDTH / 2.0f) + EXO_MARGIN;
    float cy = (BODY_HEIGHT / 2.0f) + EXO_MARGIN;
    float cz = (BODY_LENGTH / 2.0f) + EXO_MARGIN;

    float pipeRad = EXO_PIPE_THICK / 2.0f;

    // Corner Boxes/Junctions
    for (int x : {-1, 1})
    {
        for (int y : {-1, 1})
        {
            for (int z : {-1, 1})
            {
                Matrix cornerLocal = TRS({cx * x, cy * y, cz * z}, Vector3UnitY, 0, {EXO_CORNER_SIZE, EXO_CORNER_SIZE, EXO_CORNER_SIZE});
                DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, cornerLocal), lighting, COLOUR_MECHANICAL);
            }
        }
    }

    // Longitudinal Pipes (Z-axis)
    for (int x : {-1, 1})
    {
        for (int y : {-1, 1})
        {
            Matrix pipeLocal = TRS(
                {cx * x, cy * y, -cz},
                {1.0f, 0.0f, 0.0f}, 90.0f * DEG2RAD,
                {pipeRad, cz * 2.0f, pipeRad});
            DrawModelWithWorldMatrix(cylModel, ParentChild(droneWorld, pipeLocal), lighting, COLOUR_FRAME);
        }
    }

    // Lateral Pipes (X-axis)
    for (int y : {-1, 1})
    {
        for (int z : {-1, 1})
        {
            Matrix pipeLocal = TRS(
                {cx, cy * y, cz * z},
                {0.0f, 0.0f, 1.0f}, 90.0f * DEG2RAD,
                {pipeRad, cx * 2.0f, pipeRad});
            DrawModelWithWorldMatrix(cylModel, ParentChild(droneWorld, pipeLocal), lighting, COLOUR_FRAME);
        }
    }

    // Vertical Pipes (Y-axis)
    for (int x : {-1, 1})
    {
        for (int z : {-1, 1})
        {
            Matrix pipeLocal = TRS(
                {cx * x, -cy, cz * z},
                Vector3UnitY, 0.0f,
                {pipeRad, cy * 2.0f, pipeRad});
            DrawModelWithWorldMatrix(cylModel, ParentChild(droneWorld, pipeLocal), lighting, COLOUR_FRAME);
        }
    }
}

void Drone::DrawGrabbers(const Matrix &droneWorld, float grabberExt)
{
    float legXBase = (BODY_WIDTH / 2.0f) + grabberExt;
    float strutWidth = grabberExt;
    float strutCenterX = (BODY_WIDTH / 2.0f) + (grabberExt / 2.0f) - 0.05f;

    // Horizontal sliding struts (Mechanical)
    Matrix leftStrutLocal = TRS({strutCenterX, -(BODY_HEIGHT / 2.0f), 0.0f}, Vector3UnitY, 0, {strutWidth, 0.08f, BODY_LENGTH * 0.4f});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, leftStrutLocal), lighting, COLOUR_MECHANICAL);
    Matrix rightStrutLocal = TRS({-strutCenterX, -(BODY_HEIGHT / 2.0f), 0.0f}, Vector3UnitY, 0, {strutWidth, 0.08f, BODY_LENGTH * 0.4f});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, rightStrutLocal), lighting, COLOUR_MECHANICAL);

    // Top Rails, Legs, and Skids (Frame)
    Matrix leftTopRailLocal = TRS({legXBase - 0.05f, -(BODY_HEIGHT / 2.0f), 0.0f}, Vector3UnitY, 0, {0.1f, 0.1f, BODY_LENGTH});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, leftTopRailLocal), lighting, COLOUR_FRAME);
    Matrix rightTopRailLocal = TRS({-(legXBase - 0.05f), -(BODY_HEIGHT / 2.0f), 0.0f}, Vector3UnitY, 0, {0.1f, 0.1f, BODY_LENGTH});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, rightTopRailLocal), lighting, COLOUR_FRAME);

    Matrix leftFrontLegLocal = TRS({legXBase - 0.05f, -(BODY_HEIGHT / 2.0f) - 0.3f, (BODY_LENGTH / 2.0f) - 0.05f}, Vector3UnitY, 0, {0.1f, 0.6f, 0.1f});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, leftFrontLegLocal), lighting, COLOUR_FRAME);
    Matrix rightFrontLegLocal = TRS({-(legXBase - 0.05f), -(BODY_HEIGHT / 2.0f) - 0.3f, (BODY_LENGTH / 2.0f) - 0.05f}, Vector3UnitY, 0, {0.1f, 0.6f, 0.1f});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, rightFrontLegLocal), lighting, COLOUR_FRAME);

    Matrix leftBackLegLocal = TRS({legXBase - 0.05f, -(BODY_HEIGHT / 2.0f) - 0.3f, -(BODY_LENGTH / 2.0f) + 0.05f}, Vector3UnitY, 0, {0.1f, 0.6f, 0.1f});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, leftBackLegLocal), lighting, COLOUR_FRAME);
    Matrix rightBackLegLocal = TRS({-(legXBase - 0.05f), -(BODY_HEIGHT / 2.0f) - 0.3f, -(BODY_LENGTH / 2.0f) + 0.05f}, Vector3UnitY, 0, {0.1f, 0.6f, 0.1f});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, rightBackLegLocal), lighting, COLOUR_FRAME);

    Matrix leftSkidLocal = TRS({legXBase - 0.05f, -(BODY_HEIGHT / 2.0f) - 0.55f, 0.0f}, Vector3UnitY, 0, {0.1f, 0.1f, BODY_LENGTH});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, leftSkidLocal), lighting, COLOUR_FRAME);
    Matrix rightSkidLocal = TRS({-(legXBase - 0.05f), -(BODY_HEIGHT / 2.0f) - 0.55f, 0.0f}, Vector3UnitY, 0, {0.1f, 0.1f, BODY_LENGTH});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, rightSkidLocal), lighting, COLOUR_FRAME);

    // Inward-facing grabber teeth (Accent)
    Matrix leftToothLocal = TRS({legXBase - 0.2f, -(BODY_HEIGHT / 2.0f) - 0.55f, 0.0f}, Vector3UnitY, 0, {0.2f, 0.05f, BODY_LENGTH * 0.4f});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, leftToothLocal), lighting, COLOUR_ACCENT);
    Matrix rightToothLocal = TRS({-(legXBase - 0.2f), -(BODY_HEIGHT / 2.0f) - 0.55f, 0.0f}, Vector3UnitY, 0, {0.2f, 0.05f, BODY_LENGTH * 0.4f});
    DrawModelWithWorldMatrix(cubeModel, ParentChild(droneWorld, rightToothLocal), lighting, COLOUR_ACCENT);
}

void Drone::DrawArmsAndRotors(const Matrix &droneWorld)
{
    for (int i = 0; i < 4; i++)
    {
        Matrix armScale = MatrixScale(ARM_WIDTH, ARM_HEIGHT, ARM_LENGTH);
        Matrix armOutwardOffset = MatrixTranslate(0.0f, 0.0f, ARM_OFFSET);
        Matrix armYawRotation = MatrixRotateY(ARM_ANGLES[i] * DEG2RAD);

        Matrix armLocal = MatrixMultiply(MatrixMultiply(armScale, armOutwardOffset), armYawRotation);
        Matrix armWorld = ParentChild(droneWorld, armLocal);
        DrawModelWithWorldMatrix(cylModel, armWorld, lighting, COLOUR_FRAME);

        Matrix unscaledRotorMountLocal = TRS({0, 0, 0.95f}, Vector3UnitY, 0, {1.0f / ARM_WIDTH, 1.0f / ARM_HEIGHT, 1.0f / ARM_LENGTH});
        Matrix rotorAnchorWorld = ParentChild(armWorld, unscaledRotorMountLocal);

        Matrix motorHousingLocal = TRS({0, -0.05f, 0}, Vector3UnitY, 0.0f, {0.1f, 0.2f, 0.1f});
        DrawModelWithWorldMatrix(cylModel, ParentChild(rotorAnchorWorld, motorHousingLocal), lighting, COLOUR_FRAME);

        float spinDirection = (i % 2 == 0) ? 1.0f : -1.0f;
        float currentShaftAngle = rotorAngle * spinDirection;

        Matrix motorShaftScale = MatrixScale(0.05f, 0.25f, 0.05f);
        Matrix motorShaftTopLocal = TRS({0, 0.05f, 0}, Vector3UnitY, currentShaftAngle * DEG2RAD, UNIT_VECTOR);
        Matrix motorShaftBottomLocal = TRS({0, -0.2f, 0}, Vector3UnitY, -currentShaftAngle * DEG2RAD, UNIT_VECTOR);

        Matrix motorShaftTopWorld = ParentChild(rotorAnchorWorld, motorShaftTopLocal);
        Matrix motorShaftBottomWorld = ParentChild(rotorAnchorWorld, motorShaftBottomLocal);

        DrawModelWithWorldMatrix(cylModel, MatrixMultiply(motorShaftScale, motorShaftTopWorld), lighting, COLOUR_MECHANICAL);
        DrawModelWithWorldMatrix(cylModel, MatrixMultiply(motorShaftScale, motorShaftBottomWorld), lighting, COLOUR_MECHANICAL);

        DrawRotorSet(motorShaftTopWorld, 0.2f);
        DrawRotorSet(motorShaftBottomWorld, 0.05f);
    }
}

void Drone::DrawRotorSet(Matrix parentShaftWorld, float yOffset)
{
    for (int j = 0; j < 3; j++)
    {
        Matrix bladeScale  = MatrixScale(0.1f, 0.02f, 0.7f);
        Matrix bladeTwist  = MatrixRotateZ(30.0f * DEG2RAD);
        Matrix bladeOffset = MatrixTranslate(0.0f, yOffset, 0.35f);
        Matrix bladeSpin   = MatrixRotateY(120.0f * j * DEG2RAD);
        Matrix bladeLocal  = MatrixMultiply(MatrixMultiply(MatrixMultiply(bladeScale, bladeTwist), bladeOffset), bladeSpin);

        DrawModelWithWorldMatrix(cubeModel, ParentChild(parentShaftWorld, bladeLocal), lighting, COLOUR_ROTORS);
    }
}