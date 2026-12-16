#include "DensityTexture.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>

namespace
{
    constexpr Color kObstacleColor = { 96, 96, 108, 255 };

    Color DensityColor(float _density)
    {
        float const t = std::clamp(_density, 0.0f, 1.0f);
        // Dégradé bleu nuit → cyan → blanc
        auto channel = [t](float _low, float _mid, float _high) {
            float const value = t < 0.5f ? _low + (_mid - _low) * t * 2.0f : _mid + (_high - _mid) * (t - 0.5f) * 2.0f;
            return static_cast<unsigned char>(value * 255.0f);
            };
        return Color{ channel(0.02f, 0.10f, 1.0f), channel(0.03f, 0.65f, 1.0f), channel(0.08f, 0.85f, 1.0f), 255 };
    }

    // Teinte selon la vitesse (bleu → cyan → vert → jaune → rouge), fondue vers le fond selon la densité
    Color VelocityColor(float _density, float _speed, float _maxSpeed)
    {
        struct Rgb { float r, g, b; };
        constexpr Rgb kBackground = { 0.02f, 0.03f, 0.08f }; // même fond que DensityColor
        constexpr Rgb kStops[] = {
            { 0.15f, 0.30f, 1.00f },
            { 0.10f, 0.85f, 1.00f },
            { 0.20f, 0.95f, 0.35f },
            { 1.00f, 0.90f, 0.15f },
            { 1.00f, 0.20f, 0.10f },
        };
        constexpr int kSegments = static_cast<int>(std::size(kStops)) - 1;

        float const opacity = std::clamp(_density, 0.0f, 1.0f);
        float const position = std::clamp(_speed / _maxSpeed, 0.0f, 1.0f) * static_cast<float>(kSegments);
        int const   segment = std::min(static_cast<int>(position), kSegments - 1);
        float const t = position - static_cast<float>(segment);
        Rgb const& low = kStops[segment];
        Rgb const& high = kStops[segment + 1];

        auto channel = [t, opacity](float _background, float _low, float _high) {
            float const hue = _low + (_high - _low) * t;
            return static_cast<unsigned char>((_background + (hue - _background) * opacity) * 255.0f);
            };
        return Color{ channel(kBackground.r, low.r, high.r), channel(kBackground.g, low.g, high.g),
                      channel(kBackground.b, low.b, high.b), 255 };
    }

    // Vorticité dv/dx − du/dy au centre de la cellule : moyenne des quatre coins, où les différences de faces MAC sont
    // centrées. L'axe y descend à l'écran : positive = sens horaire
    float CellVorticity(FluidGrid const& _grid, std::size_t _idx)
    {
        std::size_t const stride = static_cast<std::size_t>(_grid.Stride());

        // Coin bas-gauche (indices) de la cellule _c
        auto corner = [&](std::size_t _c) {
            return (_grid.v[_c] - _grid.v[_c - 1]) - (_grid.u[_c] - _grid.u[_c - stride]);
            };

        float const sum = corner(_idx) + corner(_idx + 1) + corner(_idx + stride) + corner(_idx + stride + 1);
        return 0.25f * sum * static_cast<float>(_grid.CellsPerSide());
    }

    Color VorticityColor(float _vorticity, float _maxVorticity)
    {
        constexpr float kBackground[] = { 0.02f, 0.03f, 0.08f }; // même fond que DensityColor
        constexpr float kClockwise[] = { 1.00f, 0.25f, 0.15f }; // rouge
        constexpr float kCounterClockwise[] = { 0.20f, 0.50f, 1.00f }; // bleu

        float const  strength = std::min(std::abs(_vorticity) / _maxVorticity, 1.0f);
        float const* target = _vorticity >= 0.0f ? kClockwise : kCounterClockwise;

        auto channel = [&](int _c) {
            return static_cast<unsigned char>((kBackground[_c] + (target[_c] - kBackground[_c]) * strength) * 255.0f);
            };
        return Color{ channel(0), channel(1), channel(2), 255 };
    }

    // Mélange des deux colorants sur le fond, au prorata de leurs densités
    Color TwoSmokesColor(float _first, float _second)
    {
        constexpr float kBackground[] = { 0.02f, 0.03f, 0.08f }; // même fond que DensityColor
        constexpr float kFirst[] = { 1.00f, 0.45f, 0.10f }; // orange
        constexpr float kSecond[] = { 0.10f, 0.65f, 1.00f }; // bleu

        float const first = std::max(0.0f, _first);
        float const second = std::max(0.0f, _second);
        float const total = first + second;
        float const opacity = std::min(total, 1.0f);
        float const share = total > 0.0f ? second / total : 0.0f;

        auto channel = [&](int _c) {
            float const smoke = kFirst[_c] + (kSecond[_c] - kFirst[_c]) * share;
            return static_cast<unsigned char>((kBackground[_c] + (smoke - kBackground[_c]) * opacity) * 255.0f);
            };
        return Color{ channel(0), channel(1), channel(2), 255 };
    }

    // _first et _second : densités des deux colorants, déjà interpolées
    Color CellColor(FluidGrid const& _grid, Config const& _config, std::size_t _idx, float _first, float _second)
    {
        if (_grid.IsSolid(_idx))
            return kObstacleColor;

        switch (_config.smokeColor)
        {
        case SmokeColor::Velocity:
        {
            vec2 const velocity = _grid.CellVelocity(_idx);
            float const speed = std::sqrt(velocity.x * velocity.x + velocity.y * velocity.y);
            return VelocityColor(_first + _second, speed, _config.maxSpeed);
        }
        case SmokeColor::Vorticity:
            return VorticityColor(CellVorticity(_grid, _idx), _config.maxVorticity);
        case SmokeColor::Density:
            break;
        }

        return _grid.IsOpen() ? TwoSmokesColor(_first, _second) : DensityColor(_first);
    }
}

void DensityTexture::Resize(int _cellsPerSide)
{
    if (m_texture.id != 0)
        UnloadTexture(m_texture);

    m_cellsPerSide = _cellsPerSide;
    m_pixels.assign(static_cast<std::size_t>(_cellsPerSide) * static_cast<std::size_t>(_cellsPerSide), BLACK);
    Image const image = { m_pixels.data(), _cellsPerSide, _cellsPerSide, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8 };
    m_texture = LoadTextureFromImage(image);
    SetTextureFilter(m_texture, TEXTURE_FILTER_BILINEAR);
    SetTextureWrap(m_texture, TEXTURE_WRAP_CLAMP);
}

void DensityTexture::Upload(FluidGrid const& _grid, PreviousDensity const& _previous, float _alpha, Config const& _config)
{
    bool const twoSmokes = _grid.IsOpen();

    for (int j = 1; j <= m_cellsPerSide; ++j)
    {
        for (int i = 1; i <= m_cellsPerSide; ++i)
        {
            std::size_t const idx = _grid.Index(i, j);
            float const first = _previous.first[idx] + _alpha * (_grid.dens[idx] - _previous.first[idx]);
            float const second = twoSmokes ? _previous.second[idx] + _alpha * (_grid.dens2[idx] - _previous.second[idx]) : 0.0f;

            m_pixels[static_cast<std::size_t>(i - 1 + (j - 1) * m_cellsPerSide)] = CellColor(_grid, _config, idx, first, second);
        }
    }

    UpdateTexture(m_texture, m_pixels.data());
}

void DensityTexture::Draw(Viewport const& _view) const
{
    Rectangle const src = { 0.0f, 0.0f, static_cast<float>(m_cellsPerSide), static_cast<float>(m_cellsPerSide) };
    Rectangle const dst = { _view.origin.x, _view.origin.y, _view.size, _view.size };
    DrawTexturePro(m_texture, src, dst, Vector2{ 0.0f, 0.0f }, 0.0f, WHITE);
}
