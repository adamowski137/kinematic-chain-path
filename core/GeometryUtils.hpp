#pragma once

#include <SDL3/SDL.h>

class GeometryUtils
{
public:
   static bool onSegment(const SDL_FPoint &p, const SDL_FPoint &q, const SDL_FPoint &r);
   static int orientation(const SDL_FPoint &p, const SDL_FPoint &q, const SDL_FPoint &r);
   static bool segmentsIntersect(const SDL_FPoint &p1, const SDL_FPoint &q1, const SDL_FPoint &p2, const SDL_FPoint &q2);
   static bool segmentIntersectsRect(const SDL_FPoint &p1, const SDL_FPoint &p2, const SDL_FRect &r);
};
