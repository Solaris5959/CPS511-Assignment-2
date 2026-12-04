#pragma once

static const char *laserFs = R"(
#version 330

in vec3 fragPos;
in vec3 fragNormal;

out vec4 finalColor;

uniform vec3  pkgCenter;
uniform vec2  pkgHalfSize;
uniform vec2  pkgAxisX;
uniform vec2  pkgAxisZ;
uniform float scanProgress;
uniform float bandHalfWidth;

void main()
{
    // Restrict effect strictly to the top face (+Y normal)
    if (normalize(fragNormal).y < 0.99) discard;

    // Project fragment into package-local XZ and enforce package-top bounds
    vec2 rel = fragPos.xz - pkgCenter.xz;
    float localX = dot(rel, pkgAxisX);
    float localZ = dot(rel, pkgAxisZ);

    if (abs(localX) > pkgHalfSize.x + 0.001 || abs(localZ) > pkgHalfSize.y + 0.001) discard;

    // Moving laser band sweeping left edge (-halfX) to right edge (+halfX)
    float scanX = mix(-pkgHalfSize.x, pkgHalfSize.x, clamp(scanProgress, 0.0, 1.0));
    float dist  = abs(localX - scanX);

    if (dist > bandHalfWidth) discard;

    // Quadratic falloff from bright white core to red glow, fading to 0 at band edge
    float t = dist / bandHalfWidth;
    float glow = (1.0 - t) * (1.0 - t);
    float core = pow(max(0.0, 1.0 - t * 3.5), 2.0);

    vec3 redGlow = vec3(1.0, 0.06, 0.04);
    vec3 color   = mix(redGlow, vec3(1.0, 1.0, 1.0), core) * glow;

    // Blended additively over the lit package top
    finalColor = vec4(color, 1.0);
}
)";