#pragma once

#include <cstddef>
#include <cstdint>

namespace Delta {

struct Point {
    int32_t x;
    int32_t y;
    uint32_t t;
    int32_t headMot;

    Point() = default;
    Point(int32_t _x, int32_t _y, uint32_t _t, int32_t _headMot = 0);

    bool inRange(Point& other);
    bool isSameDirection(const Point& other) const;
};

int64_t hypotsqrd(Point& a, Point& b);

#ifdef __WIN32

constexpr std::size_t MAX_CORDS_SIZE = 43200;

#elif STM32H7A3xx

constexpr std::size_t MAX_CORDS_SIZE = 6000; // 10 minutes of driving at 10hz

#endif

struct Cords {
    std::size_t size{};
    Point* data = nullptr;

    void push_back(const Point& point);
};

} // namespace Delta
