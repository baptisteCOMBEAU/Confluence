#include "render/Draw.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include <glm/geometric.hpp>
#include <glm/gtc/constants.hpp>

namespace
{
    enum class Shape { Circle, CircleWF, Rec, RecWF, Line2D, Text, Sphere, SphereWF, Cube, CubeWF, Line3D };

    struct Command
    {
        Shape       shape;
        vec3        a;
        vec3        b;
        float       radius;
        Color       colorStart;
        Color       colorEnd;
        std::string text;
        float       thickness = 1.0f;   // 2D outlines and lines
    };

    std::vector<Command> s_2d;
    std::vector<Command> s_3d;
    
    Rectangle CenteredRec(vec2 _center, vec2 _size)
    {
        return Rectangle{ _center.x - _size.x * 0.5f, _center.y - _size.y * 0.5f, _size.x, _size.y };
    }

    Vector2 V2(vec2 _v) { return Vector2{ _v.x, _v.y }; }

    // raylib culls triangles that are not counter-clockwise on screen (y down), so fix the winding here.
    void GradientTriangle(vec2 _a, vec2 _b, vec2 _c, Color _ca, Color _cb, Color _cc)
    {
        vec2 const ab = _b - _a;
        vec2 const ac = _c - _a;
        if (ab.x * ac.y - ab.y * ac.x > 0.0f)
        {
            std::swap(_b, _c);
            std::swap(_cb, _cc);
        }
        DrawTriangleGradient(V2(_a), V2(_b), V2(_c), _ca, _cb, _cc);
    }

    // Quad a-b-c-d (in order around its edge), split into two triangles.
    void GradientQuad(vec2 _a, vec2 _b, vec2 _c, vec2 _d, Color _ca, Color _cb, Color _cc, Color _cd)
    {
        GradientTriangle(_a, _b, _c, _ca, _cb, _cc);
        GradientTriangle(_a, _c, _d, _ca, _cc, _cd);
    }

    // Vertical gradient over the rectangle; _top / _bottom are the colors at the y range [_y0, _y1].
    void GradientRec(Rectangle _r, float _y0, float _y1, Color _top, Color _bottom)
    {
        float const span = std::max(_y1 - _y0, 1e-6f);
        Color const t = ColorLerp(_top, _bottom, (_r.y - _y0) / span);
        Color const b = ColorLerp(_top, _bottom, (_r.y + _r.height - _y0) / span);
        DrawRectangleGradientEx(_r, t, b, b, t);   // top-left, bottom-left, bottom-right, top-right
    }

    void GradientRing(vec2 _center, float _inner, float _outer, Color _cin, Color _cout)
    {
        int const segments = std::clamp(static_cast<int>(_outer), 24, 128);
        float const step = glm::two_pi<float>() / static_cast<float>(segments);

        for (int i = 0; i < segments; ++i)
        {
            vec2 const d0 = { std::cos(step * i),       std::sin(step * i) };
            vec2 const d1 = { std::cos(step * (i + 1)), std::sin(step * (i + 1)) };
            GradientQuad(_center + d0 * _inner, _center + d0 * _outer, _center + d1 * _outer, _center + d1 * _inner,
                         _cin, _cout, _cout, _cin);
        }
    }

    void GradientRecLines(Rectangle _r, float _thickness, Color _top, Color _bottom)
    {
        float const t  = std::min(_thickness, std::min(_r.width, _r.height) * 0.5f);
        float const y0 = _r.y;
        float const y1 = _r.y + _r.height;

        GradientRec({ _r.x, _r.y,      _r.width, t }, y0, y1, _top, _bottom);                              // top
        GradientRec({ _r.x, y1 - t,    _r.width, t }, y0, y1, _top, _bottom);                              // bottom
        GradientRec({ _r.x, _r.y + t,  t, _r.height - 2.0f * t }, y0, y1, _top, _bottom);                  // left
        GradientRec({ _r.x + _r.width - t, _r.y + t, t, _r.height - 2.0f * t }, y0, y1, _top, _bottom);    // right
    }

    void GradientLine(vec2 _a, vec2 _b, float _thickness, Color _ca, Color _cb)
    {
        vec2 const dir = _b - _a;
        float const len = glm::length(dir);
        if (len <= 0.0f)
            return;

        vec2 const n = vec2(-dir.y, dir.x) / len * (_thickness * 0.5f);
        GradientQuad(_a + n, _a - n, _b - n, _b + n, _ca, _ca, _cb, _cb);
    }
}

void Draw::Circle(vec2 _pos, float _radius, Color _color)
{
    s_2d.push_back({ Shape::Circle, vec3(_pos, 0.0f), vec3(0.0f), _radius, _color, _color, {} });
}

void Draw::CircleWF(vec2 _pos, float _radius, Color _color, float _thickness)
{
    s_2d.push_back({ Shape::CircleWF, vec3(_pos, 0.0f), vec3(0.0f), _radius, _color, _color, {}, _thickness });
}

void Draw::Square(vec2 _pos, float _size, Color _color)
{
    Rec(_pos, vec2(_size), _color);
}

void Draw::SquareWF(vec2 _pos, float _size, Color _color, float _thickness)
{
    RecWF(_pos, vec2(_size), _color, _thickness);
}

void Draw::Rec(vec2 _pos, vec2 _size, Color _color)
{
    s_2d.push_back({ Shape::Rec, vec3(_pos, 0.0f), vec3(_size, 0.0f), 0.0f, _color, _color, {} });
}

void Draw::RecWF(vec2 _pos, vec2 _size, Color _color, float _thickness)
{
    s_2d.push_back({ Shape::RecWF, vec3(_pos, 0.0f), vec3(_size, 0.0f), 0.0f, _color, _color, {}, _thickness });
}

void Draw::Line(vec2 _pos1, vec2 _pos2, Color _color, float _thickness)
{
    s_2d.push_back({ Shape::Line2D, vec3(_pos1, 0.0f), vec3(_pos2, 0.0f), 0.0f, _color, _color, {}, _thickness });
}

void Draw::Text(vec2 _pos, std::string _text, Color _color)
{
    s_2d.push_back({ Shape::Text, vec3(_pos, 0.0f), vec3(0.0f), 0.0f, _color, _color, std::move(_text) });
}

void Draw::Circle(vec2 _pos, float _radius, Color _inner, Color _outer)
{
    s_2d.push_back({ Shape::Circle, vec3(_pos, 0.0f), vec3(0.0f), _radius, _inner, _outer, {} });
}

void Draw::CircleWF(vec2 _pos, float _radius, Color _inner, Color _outer, float _thickness)
{
    s_2d.push_back({ Shape::CircleWF, vec3(_pos, 0.0f), vec3(0.0f), _radius, _inner, _outer, {}, _thickness });
}

void Draw::Square(vec2 _pos, float _size, Color _top, Color _bottom)
{
    Rec(_pos, vec2(_size), _top, _bottom);
}

void Draw::SquareWF(vec2 _pos, float _size, Color _top, Color _bottom, float _thickness)
{
    RecWF(_pos, vec2(_size), _top, _bottom, _thickness);
}

void Draw::Rec(vec2 _pos, vec2 _size, Color _top, Color _bottom)
{
    s_2d.push_back({ Shape::Rec, vec3(_pos, 0.0f), vec3(_size, 0.0f), 0.0f, _top, _bottom, {} });
}

void Draw::RecWF(vec2 _pos, vec2 _size, Color _top, Color _bottom, float _thickness)
{
    s_2d.push_back({ Shape::RecWF, vec3(_pos, 0.0f), vec3(_size, 0.0f), 0.0f, _top, _bottom, {}, _thickness });
}

void Draw::Line(vec2 _pos1, vec2 _pos2, Color _start, Color _end, float _thickness)
{
    s_2d.push_back({ Shape::Line2D, vec3(_pos1, 0.0f), vec3(_pos2, 0.0f), 0.0f, _start, _end, {}, _thickness });
}

void Draw::Sphere(vec3 _pos, float _radius, Color _color)
{
    s_3d.push_back({ Shape::Sphere, _pos, vec3(0.0f), _radius, _color, _color, {} });
}

void Draw::SphereWF(vec3 _pos, float _radius, Color _color)
{
    s_3d.push_back({ Shape::SphereWF, _pos, vec3(0.0f), _radius, _color, _color, {} });
}

void Draw::Cube(vec3 _pos, vec3 _size, Color _color)
{
    s_3d.push_back({ Shape::Cube, _pos, _size, 0.0f, _color, _color, {} });
}

void Draw::CubeWF(vec3 _pos, vec3 _size, Color _color)
{
    s_3d.push_back({ Shape::CubeWF, _pos, _size, 0.0f, _color, _color, {} });
}

void Draw::Line(vec3 _pos1, vec3 _pos2, Color _color)
{
    s_3d.push_back({ Shape::Line3D, _pos1, _pos2, 0.0f, _color, _color, {} });
}

void Draw::Flush3D()
{
    for (Command const& c : s_3d)
    {
        switch (c.shape)
        {
        case Shape::Cube:     DrawCubeV(ToRl(c.a), ToRl(c.b), c.colorStart); break;
        case Shape::CubeWF:   DrawCubeWiresV(ToRl(c.a), ToRl(c.b), c.colorStart); break;
        case Shape::Sphere:   DrawSphere(ToRl(c.a), c.radius, c.colorStart); break;
        case Shape::SphereWF: DrawSphereWires(ToRl(c.a), c.radius, 8, 8, c.colorStart); break;
        case Shape::Line3D:   DrawLine3D(ToRl(c.a), ToRl(c.b), c.colorStart); break;
        default: break;
        }
    }
    s_3d.clear();
}

void Draw::Flush2D()
{
    for (Command const& c : s_2d)
    {
        vec2 const a = vec2(c.a);
        vec2 const b = vec2(c.b);
        float const ringInner = std::max(c.radius - c.thickness, 0.0f);

        // Same start and end color: use raylib's solid calls, they are cheaper than the gradient path.
        if (ColorIsEqual(c.colorStart, c.colorEnd))
        {
            switch (c.shape)
            {
            case Shape::Circle:   DrawCircleV(ToRl(a), c.radius, c.colorStart); break;
            // Ring from (radius - thickness) to radius; 0 segments lets raylib pick enough to stay smooth
            case Shape::CircleWF: DrawRing(ToRl(a), ringInner, c.radius, 0.0f, 360.0f, 0, c.colorStart); break;
            case Shape::Rec:      DrawRectangleRec(CenteredRec(a, b), c.colorStart); break;
            case Shape::RecWF:    DrawRectangleLinesEx(CenteredRec(a, b), c.thickness, c.colorStart); break;
            case Shape::Line2D:   DrawLineEx(ToRl(a), ToRl(b), c.thickness, c.colorStart); break;
            case Shape::Text:     DrawText(c.text.c_str(), static_cast<int>(a.x), static_cast<int>(a.y), 20, c.colorStart); break;
            default: break;
            }
            continue;
        }

        switch (c.shape)
        {
        case Shape::Circle:   DrawCircleGradient(ToRl(a), c.radius, c.colorStart, c.colorEnd); break;
        case Shape::CircleWF: GradientRing(a, ringInner, c.radius, c.colorStart, c.colorEnd); break;
        case Shape::Rec:
        {
            Rectangle const r = CenteredRec(a, b);
            GradientRec(r, r.y, r.y + r.height, c.colorStart, c.colorEnd);
            break;
        }
        case Shape::RecWF:    GradientRecLines(CenteredRec(a, b), c.thickness, c.colorStart, c.colorEnd); break;
        case Shape::Line2D:   GradientLine(a, b, c.thickness, c.colorStart, c.colorEnd); break;
        case Shape::Text:     DrawText(c.text.c_str(), static_cast<int>(a.x), static_cast<int>(a.y), 20, c.colorStart); break;
        default: break;
        }
    }
    s_2d.clear();
}

Vector2 Draw::ToRl(vec2 _pos)
{
    return Vector2{ _pos.x, _pos.y };
}

Vector3 Draw::ToRl(vec3 _pos)
{
    return Vector3{ _pos.x, _pos.y, _pos.z };
}
