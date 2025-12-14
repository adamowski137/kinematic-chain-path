#include "GeometryUtils.hpp"
#include <algorithm>
#include <cmath>

bool GeometryUtils::onSegment(const SDL_FPoint &p, const SDL_FPoint &q, const SDL_FPoint &r)
{
    return q.x <= std::max(p.x, r.x) + 1e-4f && q.x + 1e-4f >= std::min(p.x, r.x) &&
           q.y <= std::max(p.y, r.y) + 1e-4f && q.y + 1e-4f >= std::min(p.y, r.y);
}

int GeometryUtils::orientation(const SDL_FPoint &p, const SDL_FPoint &q, const SDL_FPoint &r)
{
    float val = (q.y - p.y) * (r.x - q.x) - (q.x - p.x) * (r.y - q.y);
    if (std::fabs(val) < 1e-6f)
        return 0;
    return (val > 0) ? 1 : 2;
}

bool GeometryUtils::segmentsIntersect(const SDL_FPoint &p1, const SDL_FPoint &q1, const SDL_FPoint &p2, const SDL_FPoint &q2)
{
    int o1 = orientation(p1, q1, p2);
    int o2 = orientation(p1, q1, q2);
    int o3 = orientation(p2, q2, p1);
    int o4 = orientation(p2, q2, q1);

    if (o1 != o2 && o3 != o4)
        return true;

    if (o1 == 0 && onSegment(p1, p2, q1))
        return true;
    if (o2 == 0 && onSegment(p1, q2, q1))
        return true;
    if (o3 == 0 && onSegment(p2, p1, q2))
        return true;
    if (o4 == 0 && onSegment(p2, q1, q2))
        return true;
    return false;
}

bool GeometryUtils::segmentIntersectsRect(const SDL_FPoint &p1, const SDL_FPoint &p2, const SDL_FRect &r)
{
    SDL_FPoint tl{r.x, r.y};
    SDL_FPoint tr{r.x + r.w, r.y};
    SDL_FPoint bl{r.x, r.y + r.h};
    SDL_FPoint br{r.x + r.w, r.y + r.h};

    if (p1.x >= r.x && p1.x <= r.x + r.w && p1.y >= r.y && p1.y <= r.y + r.h)
        return true;
    if (p2.x >= r.x && p2.x <= r.x + r.w && p2.y >= r.y && p2.y <= r.y + r.h)
        return true;

    return segmentsIntersect(p1, p2, tl, tr) || segmentsIntersect(p1, p2, tr, br) ||
           segmentsIntersect(p1, p2, br, bl) || segmentsIntersect(p1, p2, bl, tl);
}
