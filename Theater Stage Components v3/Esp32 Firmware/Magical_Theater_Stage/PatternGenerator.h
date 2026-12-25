#pragma once
#include "StageTypes.h"

constexpr const char* patterns[] = {"wave","plus","ripple","spiral"};
constexpr float durations[] = {2.6f,4.f,2.1f,7.4f};

class PatternGenerator {
  static float bump(float x) { return x<=0 || x>=1 ? 0 : sinf(PI*x); }
public:
  static float value(int pattern, int i, float t) {
    int r=i/4, c=i%4;
    switch (pattern) {
      case 0: return bump(t-(r+c)*.25f);
      case 1: return t<2 ? ((r==1||r==2||c==1||c==2) ? bump(t/2) : 0)
                         : ((r==c||r+c==3) ? bump((t-2)/2) : 0);
      case 2: return bump((t-hypotf(r-1.5f,c-1.5f)*.5f)/.9f);
      default:
        static constexpr int rank[] = {0,1,2,3,11,12,13,4,10,15,14,5,9,8,7,6};
        float p=t*5;
        return fmaxf(0,1-fabsf((p<=18.5f?p-3.5f:33.5f-p)-rank[i])/3.5f);
    }
  }
};
