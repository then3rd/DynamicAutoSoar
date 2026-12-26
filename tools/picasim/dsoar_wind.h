// Wind over a ridge for PicaSim: a separated shear layer, and the compression over the crest.
// tools/build_picasim.sh adds it to PicaSim's Environment.cpp (see wind.patch); tests/test_picasim_wind.py checks it.
//
// The "sheet" is PicaSim's zero-flow surface: the terrain, or the streamline that separates from the crest.
// Heights are in m, speeds in m/s. Nothing here depends on PicaSim.
#pragma once

#include <algorithm>
#include <cmath>

namespace dsoar
{

inline float clamp(float x, float lo, float hi) { return std::min(std::max(x, lo), hi); }

// --- sheet --------------------------------------------------------------------------------------------

/// Greatest fall of the sheet's slope per m downwind. d2 is PicaSim's own limit, which also decides where the flow
/// reattaches. An upward slope behind the crest dies out over `flatten` m on top of that: the wind bends it over.
inline float sheetCurvature(float d2, float slope, float flatten = 15.0f)
{
    return d2 + std::max(slope, 0.0f) / flatten;
}

// --- shear layer --------------------------------------------------------------------------------------

struct Layer
{
    float thickness; ///< vorticity thickness, m
    float separated; ///< 0 where the flow is attached, 1 in a fully developed lee
};

/// depth: sheet above terrain. fetch: distance downwind of where the flow separated.
inline Layer layerAt(float depth, float fetch, float thickness0, float growth)
{
    const float d = thickness0 + growth * std::max(fetch, 0.0f);
    return {d, clamp(depth / d, 0.0f, 1.0f) * clamp(fetch / 4.0f, 0.0f, 1.0f)};
}

/// Weak reverse flow under the layer; a shallow lee has no room for it.
inline float leeSpeed(float wind, float rotor, float depth)
{
    return -0.5f * rotor * wind * clamp(depth / 10.0f, 0.0f, 1.0f);
}

/// Horizontal speed at height z above the sheet, from the speeds of attached flow, of the wind above the layer, and in the lee.
inline float layerSpeed(float attached, float outer, float lee, float z, const Layer& layer)
{
    const float sheared = lee + (outer - lee) * 0.5f * (1.0f + std::tanh(2.0f * z / layer.thickness));
    return attached + (sheared - attached) * layer.separated;
}

// --- turbulence of the layer --------------------------------------------------------------------------

/// Amplitude of a sin*sin wave (RMS 1/2) of the given wavelength, one of n that together have an RMS of 0.15 of the
/// speed difference across the layer. Most of it is in eddies about four layer thicknesses long.
/// gradient: du/dz here, which makes it strongest in the middle of the layer.
inline float eddyAmplitude(const float* wavelengths, int n, int i, float gradient, const Layer& layer)
{
    const float peak = std::max(4.0f * layer.thickness, wavelengths[0]);
    float sum = 0.0f, mine = 0.0f;
    for (int j = 0; j != n; ++j)
    {
        const float x = std::log(wavelengths[j] / peak);
        const float w = std::exp(-x * x);
        sum += w * w;
        if (j == i)
            mine = w;
    }
    return 2.0f * 0.15f * std::fabs(gradient) * layer.thickness * layer.separated * mine / std::sqrt(sum);
}

// --- compression and lift -----------------------------------------------------------------------------

struct Flow
{
    float u, w; ///< horizontal change and vertical speed, as fractions of the free wind
};

/// Linear potential flow over the sheet, z above it. height(r) is the sheet r m downwind of here (negative: upwind).
///     u = 1/pi * int f'(x') (x-x') / ((x-x')^2 + z^2) dx'     w = 1/pi * int f'(x') z / ((x-x')^2 + z^2) dx'
/// over cells that grow with distance, out to 580 m, each with its mean slope and its exact weight. One integral gives
/// the slower air at the foot, the faster air over the crest, the lift, and how they fade with height.
/// zMin: no finer than this for u, which linear theory lets grow without limit at a sharp crest.
template <class Height>
Flow hillFlow(const Height& height, float z, float zMin = 3.0f)
{
    const float zu = std::max(z, zMin), zw = std::max(z, 0.01f);
    float r = 2.0f, up = height(-r), down = height(r);
    float u = 0.0f, w = (down - up) / (2.0f * r) * 2.0f * std::atan(r / zw);
    for (int k = 0; k != 14; ++k)
    {
        const float r1 = 1.5f * r, up1 = height(-r1), down1 = height(r1);
        const float slopeUp = (up - up1) / (r1 - r), slopeDown = (down1 - down) / (r1 - r);
        u += (slopeUp - slopeDown) * 0.5f * std::log((r1 * r1 + zu * zu) / (r * r + zu * zu));
        w += (slopeUp + slopeDown) * (std::atan(r1 / zw) - std::atan(r / zw));
        r = r1, up = up1, down = down1;
    }
    const float pi = 3.14159265f;
    return {u / pi, w / pi};
}

/// Factor on the wind above the layer. Linear theory overshoots on steep hills, hence the limits.
inline float crestGain(float u, float strength)
{
    return 1.0f + clamp(strength * u, -0.4f, 0.8f);
}

} // namespace dsoar
