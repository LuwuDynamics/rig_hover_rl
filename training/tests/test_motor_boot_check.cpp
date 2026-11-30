#include <cassert>
#include <initializer_list>
#include "motor_boot_check.h"

int main() {
    MotorBootCheck check;
    assert(!check.Status(5000000).timed_out);
    check.Start(5000000);
    check.Observe(3, 5010000);
    assert(!check.Status(5010000).head);
    check.Observe(3, 5030000);
    assert(check.Status(5030000).head == 3);
    check.Observe(1, 5040000);
    check.Observe(11, 5060000);
    assert(!check.Status(5060000).wheel1);  // Responses from alternate IDs cannot be combined.
    check.Observe(11, 5080000);
    assert(check.Status(5080000).wheel1 == 11);
    check.Observe(99, 5100000);
    check.Start(6500000);
    assert(!check.Status(6999999).timed_out);
    const auto missing = check.Status(7000000);
    assert(missing.timed_out && !missing.ready() && !missing.wheel1 && !missing.head);

    for (int id : {3, 11, 21}) {
        check.Observe(id, 7020000);  // Stale frames cannot confirm recovery.
    }
    assert(!check.Status(7020000).ready());
    for (int id : {3, 11, 21}) check.Observe(id, 7040000);
    const auto recovered = check.Status(7050000);
    assert(recovered.ready() && recovered.wheel1 == 11 && recovered.wheel2 == 21);
    assert(check.Status(10000000).ready());  // Startup gate does not change running-mode guards.

    MotorBootCheck legacy;
    legacy.Start(0);
    for (int id : {1, 2, 3}) {
        legacy.Observe(id, 20000);
    }
    for (int id : {1, 2, 3}) legacy.Observe(id, 40000);
    assert(legacy.Status(40000).ready());
    MotorBootStatus partial{3, 1, 0, true};
    assert(!partial.MatchesSavedWheels(0));
    assert(partial.MatchesSavedWheels((1 << 8) | 2));
    assert(!partial.MatchesSavedWheels((11 << 8) | 21));
}
