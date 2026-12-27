#include "../RS/DemoFeedback.h"
#include "fixture.h"
int main() {
    static RobStride_Motor priv(0x7F, false), mit(0x7F, true);
    uint8_t data[] = {0x7F, 0x80, 0, 0x80, 8, 0, 1, 4};
    RouteDemoFeedback(priv, mit, data, CAN_ID_STD, CAN_RTR_DATA, 8, 0xFD);
    assert(mit.Pos_Info.Temp == 26.f && priv.Pos_Info.Temp == 0);
    data[7] = 104;
    RouteDemoFeedback(priv, mit, data, CAN_ID_EXT, CAN_RTR_DATA, 8, 0x02807FFD);
    assert(mit.Pos_Info.Temp == 26.f && priv.Pos_Info.Temp == 36.f);
    RouteDemoFeedback(priv, mit, data, CAN_ID_STD, CAN_RTR_DATA, 6, 0xFD);
    RouteDemoFeedback(priv, mit, data, CAN_ID_STD, CAN_RTR_REMOTE, 8, 0xFD);
    assert(mit.Pos_Info.Temp == 26.f);
}
