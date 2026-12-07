#include "render/Draw.h"

#include <algorithm>
#include <utility>
#include <vector>

namespace
{
    enum class Shape { Circle, CircleWF, Rec, RecWF, Line2D, Text, Sphere, SphereWF, Cube, CubeWF, Line3D };

    struct Command
    {
        Shape       shape;
        vec3        a;
        vec3        b;
        float       radius;
        Color       color;
        std::string text;
        float       thickness = 1.0f;   // 2D outlines and lines
    };

    std::vector<Command> s_2d;
    std::vector<Command> s_3d;
    
    Rectangle CenteredRec(vec2 _center, vec2 _size)
    {
        return Rectangle{ _center.x - _size.x * 0.5f, _center.y - _size.y * 0.5f, _size.x, _size.y };
    }
}

void Draw::Circle(vec2 _pos, float _radius, Color _color)
{
    s_2d.push_back({ Shape::Circle, vec3(_pos, 0.0f), vec3(0.0f), _radius, _color, {} });
}

void Draw::CircleWF(vec2 _pos, float _radius, Color _color, float _thickness)
{
    s_2d.push_back({ Shape::CircleWF, vec3(_pos, 0.0f), vec3(0.0f), _radius, _color, {}, _thickness });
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
    s_2d.push_back({ Shape::Rec, vec3(_pos, 0.0f), vec3(_size, 0.0f), 0.0f, _color, {} });
}

void Draw::RecWF(vec2 _pos, vec2 _size, Color _color, float _thickness)
{
    s_2d.push_back({ Shape::RecWF, vec3(_pos, 0.0f), vec3(_size, 0.0f), 0.0f, _color, {}, _thickness });
}

void Draw::Line(vec2 _pos1, vec2 _pos2, Color _color, float _thickness)
{
    s_2d.push_back({ Shape::Line2D, vec3(_pos1, 0.0f), vec3(_pos2, 0.0f), 0.0f, _color, {}, _thickness });
}

void Draw::Text(vec2 _pos, std::string _text, Color _color)
{
    s_2d.push_back({ Shape::Text, vec3(_pos, 0.0f), vec3(0.0f), 0.0f, _color, std::move(_text) });
}

void Draw::Sphere(vec3 _pos, float _radius, Color _color)
{
    s_3d.push_back({ Shape::Sphere, _pos, vec3(0.0f), _radius, _color, {} });
}

void Draw::SphereWF(vec3 _pos, float _radius, Color _color)
{
    s_3d.push_back({ Shape::SphereWF, _pos, vec3(0.0f), _radius, _color, {} });
}

void Draw::Cube(vec3 _pos, vec3 _size, Color _color)
{
    s_3d.push_back({ Shape::Cube, _pos, _size, 0.0f, _color, {} });
}

void Draw::CubeWF(vec3 _pos, vec3 _size, Color _color)
{
    s_3d.push_back({ Shape::CubeWF, _pos, _size, 0.0f, _color, {} });
}

void Draw::Line(vec3 _pos1, vec3 _pos2, Color _color)
{
    s_3d.push_back({ Shape::Line3D, _pos1, _pos2, 0.0f, _color, {} });
}

void Draw::Flush3D()
{
    for (Command const& c : s_3d)
    {
        switch (c.shape)
        {
        case Shape::Cube:     DrawCubeV(ToRl(c.a), ToRl(c.b), c.color); break;
        case Shape::CubeWF:   DrawCubeWiresV(ToRl(c.a), ToRl(c.b), c.color); break;
        case Shape::Sphere:   DrawSphere(ToRl(c.a), c.radius, c.color); break;
        case Shape::SphereWF: DrawSphereWires(ToRl(c.a), c.radius, 8, 8, c.color); break;
        case Shape::Line3D:   DrawLine3D(ToRl(c.a), ToRl(c.b), c.color); break;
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

        switch (c.shape)
        {
        case Shape::Circle:   DrawCircleV(ToRl(a), c.radius, c.color); break;
        // Ring from (radius - thickness) to radius; 0 segments lets raylib pick enough to stay smooth
        case Shape::CircleWF: DrawRing(ToRl(a), std::max(c.radius - c.thickness, 0.0f), c.radius, 0.0f, 360.0f, 0, c.color); break;
        case Shape::Rec:      DrawRectangleRec(CenteredRec(a, b), c.color); break;
        case Shape::RecWF:    DrawRectangleLinesEx(CenteredRec(a, b), c.thickness, c.color); break;
        case Shape::Line2D:   DrawLineEx(ToRl(a), ToRl(b), c.thickness, c.color); break;
        case Shape::Text:     DrawText(c.text.c_str(), static_cast<int>(a.x), static_cast<int>(a.y), 20, c.color); break;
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
