#pragma once
#include <array>
#include <cmath>
#include <string>

namespace g1_navigation::recovery {
// Direction checks and a small episode budget serve different purposes.
// Finishing a short exit is not evidence of navigation progress: only the
// supervisor's measured tracking progress or a new goal renews this budget.
struct EscapeAttempts {
  static constexpr unsigned limit=3;
  unsigned started=0;
  unsigned spent=0;
  std::array<unsigned,8> transient{};
  std::array<double,8> retry_at{};
  bool available(unsigned sector,double now) const {
    return started<limit && sector<8 && std::isfinite(now) && !(spent&(1u<<sector)) &&
        now>=retry_at[sector];
  }
  bool begin() {
    if(started>=limit)return false;
    ++started;return true;
  }
  void finish(unsigned sector,bool retryable,double now) {
    if(sector>=8)return;
    if(!retryable||!std::isfinite(now))spent|=1u<<sector;
    else {++transient[sector];retry_at[sector]=now+2.;}
  }
  void complete(unsigned sector) {
    if(sector<8){transient[sector]=0;retry_at[sector]=0.;}
  }
  unsigned exhausted() const {return spent;}
};

template<class Uuid> std::string escapeGoalId(const Uuid& uuid) {
  constexpr char hex[]="0123456789abcdef";
  std::string out;out.reserve(uuid.size()*2);
  for(auto byte:uuid){out+=hex[byte>>4];out+=hex[byte&15];}
  return out;
}
}
