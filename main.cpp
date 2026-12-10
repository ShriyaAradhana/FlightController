#include "sim/harness.h"

int main() {
    sim::Harness harness;
  //scenarios @aradhana.
    harness.run(5.0, 0.001);

    return 0;
}
