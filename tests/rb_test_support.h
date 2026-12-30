#pragma once
#include "../ReBrewie/RabalderDiagnostics.h"
#include <vector>
#include <cassert>
struct RBTestEvent { RBEvent id; uint16_t a,b,c,d; };
static std::vector<RBTestEvent> rbEvents;
static void RBLog(RBEvent id, uint16_t a=0, uint16_t b=0, uint16_t c=0, uint16_t d=0) {
  rbEvents.push_back({id,a,b,c,d});
}
static bool rbHas(RBEvent id, uint16_t a, uint16_t b) {
  for (const auto& event:rbEvents) if(event.id==id && event.a==a && event.b==b) return true;
  return false;
}
static void rbBefore(RBEvent first,RBEvent second) {
  for (auto& ev:rbEvents) {
    assert(ev.id!=second);
    if(ev.id==first) return;
  }
  assert(false);
}
