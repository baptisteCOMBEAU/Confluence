#pragma once

#include <raylib.h>
#include <string>

#include "core/Types.h"

class Draw
{
public:
    // 2D, screen space (pixels). _thickness is the outline / line width in pixels;
    // outlines grow inward, so a shape never draws outside its size.
    static void Circle(vec2 _pos, float _radius, Color _color);
    static void CircleWF(vec2 _pos, float _radius, Color _color, float _thickness = 1.0f);
    static void Square(vec2 _pos, float _size, Color _color);
    static void SquareWF(vec2 _pos, float _size, Color _color, float _thickness = 1.0f);
    static void Rec(vec2 _pos, vec2 _size, Color _color);
    static void RecWF(vec2 _pos, vec2 _size, Color _color, float _thickness = 1.0f);
    static void Line(vec2 _pos1, vec2 _pos2, Color _color, float _thickness = 1.0f);
    static void Text(vec2 _pos, std::string _text, Color _color);

    // 2D gradients. Circles go from the center (or the ring's inner edge) to the rim,
    // rectangles from top to bottom, lines from _pos1 to _pos2.
    static void Circle(vec2 _pos, float _radius, Color _inner, Color _outer);
    static void CircleWF(vec2 _pos, float _radius, Color _inner, Color _outer, float _thickness = 1.0f);
    static void Square(vec2 _pos, float _size, Color _top, Color _bottom);
    static void SquareWF(vec2 _pos, float _size, Color _top, Color _bottom, float _thickness = 1.0f);
    static void Rec(vec2 _pos, vec2 _size, Color _top, Color _bottom);
    static void RecWF(vec2 _pos, vec2 _size, Color _top, Color _bottom, float _thickness = 1.0f);
    static void Line(vec2 _pos1, vec2 _pos2, Color _start, Color _end, float _thickness = 1.0f);

    static void Sphere(vec3 _pos, float _radius, Color _color);
    static void SphereWF(vec3 _pos, float _radius, Color _color);
    static void Cube(vec3 _pos, vec3 _size, Color _color);
    static void CubeWF(vec3 _pos, vec3 _size, Color _color);
    static void Line(vec3 _pos1, vec3 _pos2, Color _color);
    
    static void Flush3D();
    static void Flush2D();
    
private:
    
    static Vector2 ToRl(vec2 _pos);
    static Vector3 ToRl(vec3 _pos);
};
