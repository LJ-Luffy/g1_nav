#pragma once
#include <array>
#include <cmath>
#include <string>

namespace g1_navigation::recovery {
// A successful exit remains available if tracking needs it again. Temporary
// data/geometry failures cool down before a fresh preflight, without locking
// a standing robot out forever. Terminal action failures spend a direction.
struct EscapeAttempts {
  unsigned spent=0;
  std::array<unsigned,8> transient{};
  std::array<double,8> retry_at{};
  bool available(unsigned sector,double now) const {
    return sector<8 && std::isfinite(now) && !(spent&(1u<<sector)) &&
        now>=retry_at[sector];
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
