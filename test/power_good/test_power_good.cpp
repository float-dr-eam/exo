#include <assert.h>
#include <stdio.h>
#include "../../src/src/PowerGoodInput.h"

int main()
{
    power_good::DebouncedInput input;
    assert(input.status() == power_good::Status::unknown);

    input.sample(true);
    input.sample(true);
    assert(input.status() == power_good::Status::unknown);
    input.sample(true);
    assert(input.status() == power_good::Status::good);

    input.sample(false);
    input.sample(true);
    assert(input.status() == power_good::Status::good);
    input.sample(false);
    input.sample(false);
    assert(input.status() == power_good::Status::good);
    input.sample(false);
    assert(input.status() == power_good::Status::low);
    puts("PASS: PGOOD stays unknown until stable and rejects short glitches");
}
