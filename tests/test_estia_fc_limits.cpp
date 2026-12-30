#include "../components/toshiba_ab/estia_fc_limits.h"
using namespace esphome::toshiba_ab;
#define CHECK(x) do { if (!(x)) return __LINE__; } while (false)
int main() {
  EstiaFcLimits limits;
  CHECK(!limits.contains(false, 34, 0));
  CHECK(limits.due(0,true,false)==0x1A);
  limits.attempted(0x1A,0);
  CHECK(limits.due(0,true,false)==0x1B);  // A failed upper read must not starve lower.
  limits.attempted(0x1B,0);
  CHECK(limits.due(59999,true,false)==0);
  CHECK(limits.due(60000,true,false)==0x1A);
  CHECK(limits.update(0x1A,55,100));
  CHECK(!limits.contains(false,34,100));
  CHECK(limits.update(0x1B,20,101));
  CHECK(limits.contains(false,20,101) && limits.contains(false,55,101));
  CHECK(!limits.contains(false,19.5f,101) && !limits.contains(false,55.5f,101));
  CHECK(limits.contains(false,65,101)==false);  // No fallback to generic 65 C.
  CHECK(limits.due(101,true,false)==0);
  CHECK(limits.due(100+EstiaFcLimits::REFRESH_MS,true,false)==0x1A);
  CHECK(limits.contains(false,34,100+EstiaFcLimits::MAX_AGE_MS));
  CHECK(!limits.contains(false,34,101+EstiaFcLimits::MAX_AGE_MS));
  limits.expire(102+EstiaFcLimits::MAX_AGE_MS);
  CHECK(!limits.contains(false,34,101));  // Expiry stays latched after a full wrap.
  CHECK(limits.reason(false,101)[0]=='s');
  limits.update(0x1A,55,200);limits.update(0x1B,60,200);
  CHECK(!limits.contains(false,55,200));
  CHECK(limits.reason(false,200)[0]=='i');
  limits.update(0x1A,19,201);limits.update(0x1B,10,201);
  CHECK(limits.reason(false,201)[0]=='e');
  limits.update(0x1A,100,202);limits.update(0x1B,0,202);
  CHECK(limits.contains(false,65,202) && !limits.contains(false,65.5f,202));
  CHECK(!limits.update(0x1A,255,203));
  CHECK(!limits.contains(false,34,203));
  CHECK(!limits.update(0x27,20,204));
  limits.unavailable(0x1A);
  CHECK(limits.reason(false,204)[0]=='n');
  CHECK(limits.due(EstiaFcLimits::REFRESH_MS,true,false)!=0x1A);
  limits.update(0x1A,55,205);  // An explicit successful manual read can recover it.
  CHECK(limits.contains(false,34,205));
  limits.update(0x18,25,206);limits.update(0x19,7,206);
  CHECK(limits.contains(true,7,206) && limits.contains(true,25,206));
  CHECK(!limits.contains(true,6.5f,206) && !limits.contains(true,25.5f,206));
  CHECK(limits.due(206,false,false)==0);
  limits.clear();
  limits.update(0x1A,55,0xFFFFFFF0u);limits.update(0x1B,20,0xFFFFFFF0u);
  CHECK(limits.contains(false,34,0x10));
  limits.clear();CHECK(!limits.contains(false,34,0x10));
  return 0;
}
